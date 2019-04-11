#include "aligners/stereouv_aligner.h"
#include "pose_tracker_se3.h"

namespace proslam {
using namespace srrg_core;

PoseTrackerSE3::PoseTrackerSE3(PoseTrackerSE3Parameters* parameters_): _parameters(parameters_) {
  LOG_INFO(std::cerr << "PoseTracker3D::PoseTracker3D|constructed" << std::endl)
}

void PoseTrackerSE3::configure() {
  LOG_INFO(std::cerr << "PoseTracker3D::configure|configuring" << std::endl)
  assert(_pose_optimizer);
  _previous_to_current_camera.setIdentity();
  _lost_landmarks.clear();

  //ds initial setup: maximal tracking window with minimal descriptor distance tolerance
  _projection_tracking_distance_pixels  = _framepoint_generator->parameters()->maximum_projection_tracking_distance_pixels;
  _current_descriptor_distance_tracking = _framepoint_generator->parameters()->minimum_descriptor_distance_tracking;
  LOG_INFO(std::cerr << "PoseTracker3D::configure|configured" << std::endl)
}

//ds dynamic cleanup
PoseTrackerSE3::~PoseTrackerSE3() {
  LOG_INFO(std::cerr << "PoseTracker3D::~PoseTracker3D|destroying" << std::endl)
    _lost_landmarks.clear();
  delete _framepoint_generator;
  delete _pose_optimizer;
  LOG_INFO(std::cerr << "PoseTracker3D::~PoseTracker3D|destroyed" << std::endl)
}

const TransformMatrix3D& PoseTrackerSE3::compute() {
  assert(_camera_left);
  assert(_context);

  //ds check if initial guess can be refined with a motion model or other input
  switch(_parameters->motion_model) {

    //ds use camera odometry as motion guess
    case Parameters::MotionModel::CONSTANT_VELOCITY: {

      //ds nothing to do, use the previous, refined motion estimate as guess for the current
      break;
    }

    //ds use camera odometry as motion guess
    case Parameters::MotionModel::CAMERA_ODOMETRY: {

      //ds initialize guess if set
      if (_context->currentFrame()){
        _previous_to_current_camera = _camera_left_in_world_guess.inverse()*_camera_left_in_world_guess_previous;
      }
      _camera_left_in_world_guess_previous = _camera_left_in_world_guess;
      break;
    }

    //ds no guess (identity)
    default: {
      _previous_to_current_camera.setIdentity();
      break;
    }
  }

  //ds create a new frame
  Frame* current_frame = _context->createFrame();
  current_frame->setCameraLeft(_camera_left);
  current_frame->setIntensityImageLeft(_intensity_image_left);
  current_frame->setCameraRight(_camera_secondary);
  current_frame->setIntensityImageRight(_image_secondary);
  current_frame->setStatus(_status);

  //ds the new frame is automatically linked to the previous
  Frame* previous_frame = current_frame->previous();

  //ds reset point configurations
  _number_of_tracked_points = 0;
  if (current_frame->localMap()) {
    for (Landmark* landmark: current_frame->localMap()->landmarksTracked()) {
      landmark->setIsCurrentlyTracked(false);
    }
    current_frame->localMap()->landmarksTracked().clear();
  }
  _context->currentlyTrackedLandmarks().clear();

  //ds initialize framepoint generator (specific)
  _framepoint_generator->initialize(current_frame);

  //ds if possible - attempt to track the points from the previous frame
  if (previous_frame) {

    //ds see if we're tracking by appearance (expecting large photometric displacements between images)
    //ds always do it for the first 2 frames (repeats after track is lost)
    bool track_by_appearance = (_status == Frame::Localizing);

    //ds search point tracks
    CHRONOMETER_START(tracking);
    _track(previous_frame, current_frame, track_by_appearance);
    CHRONOMETER_STOP(tracking);
  }

  //ds check previous tracker status
  switch(_status) {

    //ds localization mode - always running on tracking by appearance with maximum window size
    case Frame::Localizing: {

      //ds if we don't have a previous frame
      if (!previous_frame) {
        break;
      }

      //ds if we got not enough tracks to evaluate for position tracking
      if (_number_of_tracked_points < _parameters->minimum_number_of_landmarks_to_track) {
        _fallbackEstimate(current_frame, previous_frame);
        break;
      }

      LOG_INFO(std::cerr << "PoseTracker3D::compute|STATE: LOCALIZING|current tracks: "
                         << _number_of_tracked_points << "/" << previous_frame->points().size()
                         << " at image: " << current_frame->identifier() << std::endl)

      //ds solve pose on frame points only
      CHRONOMETER_START(pose_optimization);
      _pose_optimizer->parameters()->enable_inverse_depth_as_information = false;
      _pose_optimizer->initialize(previous_frame, current_frame, _previous_to_current_camera);
      _pose_optimizer->converge();
      CHRONOMETER_STOP(pose_optimization);

      //ds if the pose computation result is not acceptable
      if (_pose_optimizer->numberOfInliers() < _parameters->minimum_number_of_landmarks_to_track) {

        //ds fall back to secondary estimate
        _fallbackEstimate(current_frame, previous_frame);
        break;
      }

      //ds compute resulting motion
      const TransformMatrix3D& previous_to_current_camera = _pose_optimizer->previousToCurrent();
      const real delta_angular                            = WorldMap::getEulerAnglesNormalizedRadians(previous_to_current_camera.linear());
      const real delta_translational                      = previous_to_current_camera.translation().norm();

        //ds if the posit result is significant enough
      if (delta_angular > _parameters->minimum_delta_angular_for_movement || delta_translational > _parameters->minimum_delta_translational_for_movement) {

        //ds update motion estimate
        _previous_to_current_camera = previous_to_current_camera;

        //ds compute current robot pose
        const TransformMatrix3D camera_left_to_world = previous_frame->cameraLeftToWorld()*_previous_to_current_camera.inverse();
        current_frame->setRobotToWorld(camera_left_to_world*_camera_left->robotToCamera());
        LOG_WARNING(std::cerr << "PoseTracker3D::compute|using posit on frame points (experimental) inliers: " << _pose_optimizer->numberOfInliers()
                  << " outliers: " << _pose_optimizer->numberOfOutliers() << " average error: " << _pose_optimizer->totalError()/_pose_optimizer->numberOfInliers() <<  std::endl)
      } else {

        //ds fall back to secondary estimate
        _fallbackEstimate(current_frame, previous_frame);
      }
      break;
    }

    //ds on the track
    case Frame::Tracking: {
      _registerRecursive(previous_frame, current_frame);
      break;
    }
    default: {
      throw std::runtime_error("invalid tracker state");
      break;
    }
  }

  //ds update context pose
  _context->setRobotToWorld(current_frame->robotToWorld());

  //ds if we processed a previous frame
  if (previous_frame) {

    //ds prune current frame points
    _prunePoints(current_frame);

    //ds recover lost points based on refined pose
    if (_parameters->enable_landmark_recovery) {
      CHRONOMETER_START(point_recovery)
      _framepoint_generator->recoverPoints(current_frame, _lost_landmarks);
      _number_of_tracked_points = current_frame->points().size();
      _number_of_tracked_landmarks = _number_of_tracked_landmarks_previous-_lost_landmarks.size();
      CHRONOMETER_STOP(point_recovery)
    }

    //ds release previous images
    previous_frame->releaseImages();
  }

  //ds trigger framepoint update and automatic landmark creation
  _updatePoints(_context, current_frame);

  //ds check if we switch to tracking state
  if (_number_of_tracked_landmarks > _parameters->minimum_number_of_landmarks_to_track) {
    _status = Frame::Tracking;
  }

  //ds compute remaining points in frame
  CHRONOMETER_START(track_creation)
  _framepoint_generator->compute(current_frame);
  CHRONOMETER_STOP(track_creation)
  current_frame->setStatus(_status);

  //ds update bookkeeping
  _number_of_tracked_landmarks_previous = _number_of_tracked_landmarks;
  _total_number_of_landmarks           += _number_of_tracked_landmarks;
  _total_number_of_tracked_points      += _number_of_tracked_points;

  //ds update stats
  _mean_number_of_framepoints = (_mean_number_of_framepoints*(_context->frames().size()-1)+current_frame->points().size())/_context->frames().size();
  _intensity_image_left.release();
  _image_secondary.release();
  return _previous_to_current_camera;
}

//ds retrieves framepoint correspondences between previous and current frame
void PoseTrackerSE3::_track(Frame* previous_frame_,
                            Frame* current_frame_,
                            const bool& track_by_appearance_) {
  assert(previous_frame_);
  assert(current_frame_);
  assert(current_frame_->localMap());

  //ds check state for current framepoint tracking configuration
  if (track_by_appearance_) {

    //ds maximimize tracking window
    _projection_tracking_distance_pixels = _framepoint_generator->parameters()->maximum_projection_tracking_distance_pixels;
  }

  //ds configure and track points in current frame
  _framepoint_generator->setProjectionTrackingDistancePixels(_projection_tracking_distance_pixels);
  _framepoint_generator->setMaximumDescriptorDistanceTracking(_current_descriptor_distance_tracking);

  //ds track points frame-to-frame (high projection confidence)
  //ds cleans and populates lost landmarks for the frame-to-frame tracking (not added to untracked buffer until recovery was performed)
  _framepoint_generator->track(current_frame_,
                               previous_frame_,
                               _previous_to_current_camera,
                               _lost_landmarks,
                               track_by_appearance_);

  //ds track remaining points frame-to-local-map (low projection confidence)
  //ds populates lost landmarks for the frame-to-local-map tracking (not added to untracked buffer until recovery was performed)
  _framepoint_generator->track(current_frame_,
                               current_frame_->localMap(),
                               _previous_to_current_camera,
                               _lost_landmarks,
                               track_by_appearance_);

  //ds adjust bookkeeping
  _number_of_tracked_landmarks = _number_of_tracked_landmarks_previous-_lost_landmarks.size();
  _number_of_tracked_points    = current_frame_->points().size();

  //ds compute tracking ratio (0,1)
  _tracking_ratio = static_cast<real>(_number_of_tracked_points)/previous_frame_->points().size();

  //ds if we're below the target - raise tracking window for next image
  if (_tracking_ratio < _parameters->good_tracking_ratio/2) {

    //ds if we still can increase the tracking window size
    if (_projection_tracking_distance_pixels < _framepoint_generator->parameters()->maximum_projection_tracking_distance_pixels) {
      _projection_tracking_distance_pixels = std::min(_projection_tracking_distance_pixels*1/_parameters->tunnel_vision_ratio,
                                                      static_cast<real>(_framepoint_generator->parameters()->maximum_projection_tracking_distance_pixels));
    }

  //ds narrow tracking window
  } else {

    //ds if we still can reduce the tracking window size
    if (_projection_tracking_distance_pixels > _framepoint_generator->parameters()->minimum_projection_tracking_distance_pixels) {
      _projection_tracking_distance_pixels = std::max(_projection_tracking_distance_pixels*_parameters->tunnel_vision_ratio,
                                                      static_cast<real>(_framepoint_generator->parameters()->minimum_projection_tracking_distance_pixels));
    }
  }

  //ds if the tracking ratio is insufficient based on several heuristics
  if (_tracking_ratio < _parameters->good_tracking_ratio                                  ||
      _number_of_tracked_points < _pose_optimizer->parameters()->minimum_number_of_inliers) {

    //ds be less restrictive in tracking
    _current_descriptor_distance_tracking += 5;
    if (_current_descriptor_distance_tracking > _framepoint_generator->parameters()->maximum_descriptor_distance_tracking) {
      _current_descriptor_distance_tracking = _framepoint_generator->parameters()->maximum_descriptor_distance_tracking;
    }

  //ds if we have a sufficiently high tracking ratio
  } else {

    //ds be more restrictive in tracking
    _current_descriptor_distance_tracking -= 5;
    if (_current_descriptor_distance_tracking < _framepoint_generator->parameters()->minimum_descriptor_distance_tracking) {
      _current_descriptor_distance_tracking = _framepoint_generator->parameters()->minimum_descriptor_distance_tracking;
    }
  }

  //ds stats
  _mean_tracking_ratio = (_context->frames().size()*_mean_tracking_ratio+_tracking_ratio)/(1+_context->frames().size());

  //ds VISUALIZATION ONLY
  current_frame_->setProjectionTrackingDistancePixels(_projection_tracking_distance_pixels);
}

void PoseTrackerSE3::_registerRecursive(Frame* previous_frame_,
                                       Frame* current_frame_,
                                       const Count& recursion_) {
  assert(_number_of_tracked_landmarks_previous != 0);

  //ds current number of tracked landmarks
  real relative_number_of_tracked_landmarks_to_previous = static_cast<real>(_number_of_tracked_landmarks)/_number_of_tracked_landmarks_previous;

  //ds if we got not enough tracks to evaluate for position tracking: robustness
  if (_number_of_tracked_landmarks == 0 || relative_number_of_tracked_landmarks_to_previous < 0.1) {
    std::cerr << "TODO (FIXME) few landmarks: " << _number_of_tracked_landmarks <<  std::endl;
    ++_number_of_recursive_registrations;

    //ds if we have recursions left (currently only two)
    if (recursion_ < 2) {

      //ds fallback to no motion model if no external info is available
      if (_parameters->motion_model != Parameters::MotionModel::CAMERA_ODOMETRY) {
        _previous_to_current_camera.setIdentity();

        //ds attempt tracking by appearance (maximum window size)
        _framepoint_generator->initialize(current_frame_, false);
        _track(previous_frame_, current_frame_, true);
        _registerRecursive(previous_frame_, current_frame_, recursion_+1);
      } else {

        //ds stick to odometry guess
        const TransformMatrix3D camera_left_to_world = previous_frame_->cameraLeftToWorld()*_previous_to_current_camera.inverse();
        current_frame_->setRobotToWorld(camera_left_to_world*_camera_left->robotToCamera());
      }
      return;
    } else {

      //ds if we have some information about the camera pose (e.g. odometry)
      if (_parameters->motion_model == Parameters::MotionModel::CAMERA_ODOMETRY) {

        //ds use fallback estimate
        _fallbackEstimate(current_frame_, previous_frame_);
      } else {

        //ds failed
        breakTrack(current_frame_);
      }
      return;
    }
  }

  //ds compute ratio between landmarks and tracked points: informative only
  const real percentage_landmarks = static_cast<real>(_number_of_tracked_landmarks)/_number_of_tracked_points;
  if (percentage_landmarks < 0.1) {
    LOG_WARNING(std::cerr << "PoseTracker3D::compute|low percentage of tracked landmarks over framepoints: " << percentage_landmarks
              << " (landmarks/framepoints: " << _number_of_tracked_landmarks << "/" << _number_of_tracked_points << ")" << std::endl)
  }

  //ds call pose solver
  CHRONOMETER_START(pose_optimization)
  _pose_optimizer->parameters()->enable_inverse_depth_as_information = true;
  _pose_optimizer->initialize(previous_frame_, current_frame_, _previous_to_current_camera);
  _pose_optimizer->converge();
  CHRONOMETER_STOP(pose_optimization)

  //ds solver deltas
  const Count number_of_inliers = _pose_optimizer->numberOfInliers();

  //ds if we have enough inliers in the pose optimization
  if (number_of_inliers > _parameters->minimum_number_of_landmarks_to_track) {

    //ds info
    if (recursion_ > 0) {
      ++_number_of_recursive_registrations;
      LOG_WARNING(std::cerr << current_frame_->identifier() << "|PoseTracker3D::_registerRecursive|recursion: " << recursion_ << "|inliers: " << number_of_inliers << std::endl)
    }

    //ds setup
    const TransformMatrix3D& previous_to_current_camera = _pose_optimizer->previousToCurrent();
    const real delta_angular       = WorldMap::getEulerAnglesNormalizedRadians(previous_to_current_camera.linear());
    const real delta_translational = previous_to_current_camera.translation().norm();

    //ds if the posit result is significant enough
    if (delta_angular > _parameters->minimum_delta_angular_for_movement || delta_translational > _parameters->minimum_delta_translational_for_movement) {
      _previous_to_current_camera = previous_to_current_camera;

      //ds compute current robot pose
      const TransformMatrix3D camera_left_to_world = previous_frame_->cameraLeftToWorld()*_previous_to_current_camera.inverse();
      current_frame_->setRobotToWorld(camera_left_to_world*_camera_left->robotToCamera());
    } else {

      //ds use fallback estimate
      _fallbackEstimate(current_frame_, previous_frame_);
    }
  } else {
    ++_number_of_recursive_registrations;
    LOG_WARNING(std::cerr << current_frame_->identifier() << "|PoseTracker3D::_registerRecursive|recursion: " << recursion_ << "|inliers: " << number_of_inliers << std::endl)

    //ds if we have recursions left (currently only two)
    if (recursion_ < 2) {

      //ds if we still can increase the tracking window size
      if (_projection_tracking_distance_pixels < _framepoint_generator->parameters()->maximum_projection_tracking_distance_pixels) {
        ++_projection_tracking_distance_pixels;
      }

      //ds attempt new tracking with the increased window size
      _framepoint_generator->initialize(current_frame_, false);
      _track(previous_frame_, current_frame_);
      _registerRecursive(previous_frame_, current_frame_, recursion_+1);
    } else {

      //ds if we have some information about the camera pose (e.g. odometry)
      if (_parameters->motion_model == Parameters::MotionModel::CAMERA_ODOMETRY) {

        //ds try fallback estimate
        _fallbackEstimate(current_frame_, previous_frame_);
      } else {

        //ds failed
        breakTrack(current_frame_);
      }
    }
  }
}

//! @breaks the track at the current frame
void PoseTrackerSE3::breakTrack(Frame* frame_) {

  //ds reset state
  LOG_WARNING(std::printf("PoseTracker3D::breakTrack|LOST TRACK at frame [%06u] with tracks: %u\n", frame_->identifier(), _number_of_tracked_points))
  _status = Frame::Localizing;

  //ds stick to previous solution - simulating a fresh start
  frame_->setRobotToWorld(frame_->previous()->robotToWorld());
  _previous_to_current_camera = TransformMatrix3D::Identity();
  _number_of_tracked_points   = 0;

  //ds reset frame in world context, triggering a restart of the pipeline
  _context->breakTrack(frame_);
}

void PoseTrackerSE3::_prunePoints(Frame* frame_) {
  _number_of_tracked_points = 0;

  //ds if we had a sufficient pose optimization - TODO parametrize in tracker
  if (_pose_optimizer->averageError() < _pose_optimizer->parameters()->maximum_error_kernel) {
    for (Index index_point = 0; index_point < frame_->points().size(); index_point++) {
      assert(frame_->points()[index_point]->previous());

      //ds only keep inlier points
      if (_pose_optimizer->inliers()[index_point]) {
        frame_->points()[_number_of_tracked_points] = frame_->points()[index_point];
        ++_number_of_tracked_points;
      } else {

        //ds remove track
        frame_->points()[index_point]->clear();
      }
    }
  } else {
    for (Index index_point = 0; index_point < frame_->points().size(); index_point++) {
      assert(frame_->points()[index_point]->previous());

      //ds keep all points which were not suppressed in the optimization
      if (_pose_optimizer->errors()[index_point] != -1) {
        frame_->points()[_number_of_tracked_points] = frame_->points()[index_point];
        ++_number_of_tracked_points;
      } else {

        //ds remove track
        frame_->points()[index_point]->clear();
      }
    }
  }
  frame_->points().resize(_number_of_tracked_points);
}

//ds updates existing or creates new landmarks for framepoints of the provided frame
void PoseTrackerSE3::_updatePoints(WorldMap* context_, Frame* frame_) {
  assert(context_);
  assert(frame_);
  CHRONOMETER_START(landmark_optimization)

  //ds first we will update the existing landmarks, at the same time potential new landmarks are memorized
  FramePointPointerVector landmark_candidates;
  _updateLandmarks(context_, frame_, landmark_candidates);

  //ds create new landmarks, checking for spatially close landmarks in the map
  //ds we want to avoid creating duplicates of landmarks based on different appearance
  _createLandmarks(context_, frame_, landmark_candidates);

  //ds update secondary points
  _updateTemporaryPoints(frame_);

  //ds compute final number of tracked landmarks
  _number_of_tracked_landmarks = context_->currentlyTrackedLandmarks().size();
  CHRONOMETER_STOP(landmark_optimization)
}

void PoseTrackerSE3::_updateLandmarks(WorldMap* context_, Frame* frame_, FramePointPointerVector& landmark_candidates_) {
  const TransformMatrix3D& robot_to_world = frame_->robotToWorld();

  //ds start landmark generation/update - reset tracks TODO remove context landmarks
  context_->currentlyTrackedLandmarks().clear();
  context_->currentlyTrackedLandmarks().reserve(frame_->points().size());
  if (frame_->localMap()) {
    frame_->localMap()->landmarksTracked().clear();
    frame_->localMap()->landmarksTracked().reserve(frame_->points().size());
  }

  //ds process each tracked framepoint (untracked ones are purged at this point)
  landmark_candidates_.reserve(frame_->points().size());
  for (FramePoint* point: frame_->points()) {
    point->setWorldCoordinates(robot_to_world*point->robotCoordinates());

    //ds skip point if tracking and not mature enough to be a landmark
    //ds skip point if its depth was estimated (i.e. not measured) TODO enable proper triangulation to allow landmarks
    if (point->trackLength() < _parameters->minimum_track_length_for_landmark_creation || point->hasUnreliableDepth()) {
      continue;
    }
    assert(point->previous());

    //ds check if the point is currently linked to a landmark (we can have holes in the framepoint chain for low confidence)
    Landmark* landmark = point->origin()->landmark();

    //ds if there's no landmark
    if (!landmark) {

      //ds bookkeep framepoint for delayed landmark generation
      landmark_candidates_.emplace_back(point);
      continue;
    }

    //ds update landmark position based on current point (triggered as we linked the landmark to the point)
    assert(!landmark->isCurrentlyTracked());
    landmark->update(point);
    landmark->setIsCurrentlyTracked(true);
    if (frame_->localMap()) {
      frame_->localMap()->landmarksTracked().emplace_back(landmark);
    }

    //ds VISUALIZATION ONLY: add landmarks to currently visible ones
    context_->currentlyTrackedLandmarks().emplace_back(landmark);
  }

  //ds update local map with the current set of updated landmarks (required for geometric landmark merging)
  if (frame_->localMap()) {
    frame_->localMap()->update(_lost_landmarks);
  }
}

void PoseTrackerSE3::_createLandmarks(WorldMap* context_,
                                      Frame* frame_,
                                      const FramePointPointerVector& landmark_candidates_) {
  Count number_of_landmarks_new = 0;
  LandmarkPointerVector landmarks_tracked;
  landmarks_tracked.reserve(landmark_candidates_.size());
  std::unordered_map<Landmark*, FramePoint*> landmark_merge_candidates;
  for (FramePoint* framepoint: landmark_candidates_) {
    assert(!framepoint->landmark());
    Landmark* landmark   = nullptr;
    Index index_landmark = 0;

    //ds if the current framepoints are connected to a local map
    if (frame_->localMap()) {

      //ds obtain world coordinates for landmark initialization
      Vector3 coordinates_in_world(Vector3::Zero());
      FramePoint* iterator = framepoint;
      while (iterator) {
        coordinates_in_world += iterator->worldCoordinates();
        iterator = iterator->previous();
      }
      coordinates_in_world /= (framepoint->trackLength()+1);

      //ds retrieve closest landmark to this candidate in the current active local map (if any)
      landmark = frame_->localMap()->getClosestLandmark(coordinates_in_world,
                                                        _framepoint_generator->parameters()->maximum_distance_for_landmark_merge_meters,
                                                        index_landmark);
    }

    //ds if a landmark with similar position could be found
    if (landmark) {
      assert(framepoint->origin() != landmark->origin());
      assert(framepoint->origin() != framepoint);

      //ds if the close landmark has been updated already by a different framepoint in this frame
      if (landmark->isCurrentlyTracked()) {
        assert(landmark->lastUpdate()->frame() == frame_);

        //ds the point is dropped for landmark creation in this frame (but still will be tracked in the next)
        continue;
      }
      assert(landmark->lastUpdate()->frame() != frame_);

      //ds check if we already have a merge candidate for this landmark
      auto iterator_merge_candidate = landmark_merge_candidates.find(landmark);
      if (iterator_merge_candidate != landmark_merge_candidates.end()) {

        //ds update the entry only if the current framepoint has a longer track (more measurements)
        if (framepoint->trackLength() > iterator_merge_candidate->second->trackLength()) {
          iterator_merge_candidate->second = framepoint;
        }
      } else {

        //ds first merge candidate, register it
        landmark_merge_candidates.insert(std::make_pair(landmark, framepoint));
      }
    } else {

      //ds create a new landmark and associate it with the current framepoint
      landmark = context_->createLandmark(framepoint);

      //ds update landmark position based on current point (triggered as we linked the landmark to the point)
      landmark->update(framepoint);
      ++number_of_landmarks_new;

      //ds add landmark to tracked buffer and make it visible
      assert(landmark->lastUpdate()->frame() == frame_);
      landmarks_tracked.emplace_back(landmark);
      landmark->setIsCurrentlyTracked(true);

      //ds VISUALIZATION ONLY: add landmarks to currently visible ones
      context_->currentlyTrackedLandmarks().emplace_back(landmark);
    }
  }

  //ds perform landmark merging for candidates
  for (auto& iterator_merge_candidate: landmark_merge_candidates) {
    Landmark* landmark     = iterator_merge_candidate.first;
    FramePoint* framepoint = iterator_merge_candidate.second;
    assert(!landmark->isCurrentlyTracked());
    assert(landmark->lastUpdate()->frame() != frame_);

    //ds in case the landmark has no overlapping framepoint history
    if (landmark->lastUpdate()->frame()->identifier() < framepoint->origin()->frame()->identifier()) {

      //ds we can add the complete new framepoint chain starting from its origin
      FramePoint* origin_before_merge = framepoint->origin();
      assert(origin_before_merge != landmark->lastUpdate()->origin());

      //ds connect new framepoints to landmarks last update
      framepoint->origin()->setPrevious(landmark->lastUpdate());
      assert(framepoint->origin()->origin() == landmark->origin());

      //ds add the framepoint chain as new measurements to the close landmark instead of creating a duplicate
      FramePoint* iterator = origin_before_merge;
      while (iterator) {
        assert(iterator->frame()->identifier() <= frame_->identifier());
        iterator->setOrigin(landmark->origin());
        landmark->update(iterator);
        iterator = iterator->next();
      }
    } else {
      assert(framepoint->frame()->identifier() > landmark->lastUpdate()->frame()->identifier());

      //ds we link as many framepoint as we can until they overlap (we definitely cannot add the origin)
      FramePoint* iterator = framepoint;
      while (iterator->frame()->identifier()-1 > landmark->lastUpdate()->frame()->identifier()) {
        iterator = iterator->previous();
        assert(iterator);
      }

      //ds disconnect earliest framepoint to add from its previous chain (otherwise it might get freed when it's old origin gets deleted)
      assert(iterator->previous());
      iterator->previous()->setNext(nullptr);

      //ds connect earliest framepoint to add to the origin of the landmarks chain
      iterator->setPrevious(landmark->lastUpdate());
      assert(iterator->origin() == landmark->origin());

      //ds add framepoints to landmark as updates
      while (iterator) {
        assert(iterator->frame()->identifier() <= frame_->identifier());
        iterator->setOrigin(landmark->origin());
        landmark->update(iterator);
        iterator = iterator->next();
      }
    }

    //ds add landmark to tracked buffer and make it visible
    assert(landmark->lastUpdate()->frame() == frame_);
    landmarks_tracked.emplace_back(landmark);
    landmark->setIsCurrentlyTracked(true);

    //ds VISUALIZATION ONLY: add landmarks to currently visible ones
    context_->currentlyTrackedLandmarks().emplace_back(landmark);
  }
  assert(landmarks_tracked.size() <= landmark_candidates_.size());

  context_->_number_of_merged_landmarks_tracking += landmark_merge_candidates.size();
  LOG_DEBUG(std::cerr << "PoseTracker3D::_createLandmarks|landmarks merged (spatial vicinity): "
                      << landmark_merge_candidates.size() << "/" << landmark_candidates_.size() << std::endl)
  LOG_DEBUG(std::cerr << "PoseTracker3D::_createLandmarks|landmarks new: "
                      << number_of_landmarks_new << "/" << landmark_candidates_.size() << std::endl)

  //ds update local map after landmark creation and merges
  if (frame_->localMap()) {
    frame_->localMap()->updateLandmarksUntracked();
    frame_->localMap()->landmarksTracked().insert(frame_->localMap()->landmarksTracked().end(), landmarks_tracked.begin(), landmarks_tracked.end());
  }
}

void PoseTrackerSE3::_updateTemporaryPoints(Frame* frame_) {
  const TransformMatrix3D& robot_to_world = frame_->robotToWorld();
  Count number_of_temporary_points = 0;
  for (FramePoint* point: frame_->temporaryPoints()) {
    assert(point->previous());

    //ds compute coordinates with refined estimate
    const PointCoordinates camera_coordinates_refined = _framepoint_generator->getPointInCamera(point->previous()->keypointLeft().pt,
                                                                                                point->keypointLeft().pt,
                                                                                                _previous_to_current_camera,
                                                                                                _camera_left->cameraMatrix());

    //ds skip invalid depths
    if (camera_coordinates_refined.z() <= 0) {
      continue;
    }

    //ds set coordinates
    point->setCameraCoordinatesLeft(camera_coordinates_refined);
    point->setRobotCoordinates(_camera_left->cameraToRobot()*camera_coordinates_refined);
    point->setWorldCoordinates(robot_to_world*point->robotCoordinates());
    frame_->temporaryPoints()[number_of_temporary_points] = point;
    ++number_of_temporary_points;
  }
  frame_->temporaryPoints().resize(number_of_temporary_points);
  LOG_DEBUG(std::cerr << "PoseTracker3D::_updateTemporaryPoints|updated points: " << frame_->temporaryPoints().size() << std::endl)
}

void PoseTrackerSE3::_fallbackEstimate(Frame* current_frame_,
                                       Frame* previous_frame_) {

  //ds if we have some information about the camera pose (e.g. odometry)
  if (_parameters->motion_model == Parameters::MotionModel::CAMERA_ODOMETRY) {

    //ds compute current robot pose
    const TransformMatrix3D camera_left_to_world = previous_frame_->cameraLeftToWorld()*_previous_to_current_camera.inverse();
    current_frame_->setRobotToWorld(camera_left_to_world*_camera_left->robotToCamera());
  } else {

    //ds reset state and stick to previous solution
    _previous_to_current_camera = TransformMatrix3D::Identity();
    current_frame_->setRobotToWorld(previous_frame_->robotToWorld());
  }
}
}
