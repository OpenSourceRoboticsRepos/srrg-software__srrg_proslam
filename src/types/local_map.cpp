#include "local_map.h"

namespace proslam {

Count LocalMap::_instances = 0;

LocalMap::LocalMap(Frame* frame_, const LocalMapParameters* parameters_):_identifier(_instances),
                                                                         _root(this),
                                                                         _keyframe(frame_),
                                                                         _parameters(parameters_) {
  assert(frame_);
  ++_instances;

  //ds create a fresh local map instance without landmarks
  clear();
  frame_->setLocalMap(this);
  _frames.push_back(frame_);
  _keyframe->setIsKeyframe(true);
}

LocalMap::LocalMap(Frame* frame_,
                   const LocalMapParameters* parameters_,
                   LocalMap* local_map_root_,
                   LocalMap* local_map_previous_): LocalMap(frame_, parameters_) {
  assert(local_map_previous_);

  //ds link this local map against the previous and the current root local map
  _root     = local_map_root_;
  _previous = local_map_previous_;
  _previous->setNext(this);
}

LocalMap::~LocalMap() {
  clear();
}

void LocalMap::clear() {
  _landmark_states.clear();
  _closures.clear();
  _frames.clear();
  _appearances.clear();
  _landmarks_tracked.clear();
  _landmarks_untracked.clear();
}

void LocalMap::addFrame(Frame* frame_) {
  frame_->setLocalMap(this);
  _frames.push_back(frame_);
}

void LocalMap::finalize() {

  //ds define local map position relative in the world based on the current key frame
  const TransformMatrix3D& world_to_local_map = _keyframe->worldToRobot();

  //ds preallocate bookkeeping with maximum allowed landmarks
  const Count maximum_number_of_landmarks = _parameters->maximum_number_of_landmarks;

  //ds update robot to local map poses for all frames in this local map
  for (Frame* frame: _frames) {
    const TransformMatrix3D& robot_to_local_map = world_to_local_map*frame->robotToWorld();
    frame->setRobotToLocalMap(robot_to_local_map);
  }

  //ds for all landmarks in this local map - currently tracked and untracked
  LandmarkPointerVector landmarks(_landmarks_tracked);
  landmarks.insert(landmarks.end(), _landmarks_untracked.begin(), _landmarks_untracked.end());
  for (Landmark* landmark: landmarks) {

    //ds create HBST matchables based on available landmark descriptors TODO move this operation into a method of the landmark
    HBSTTree::MatchableVector matchables(landmark->_descriptors.size());
    for (Count u = 0; u < matchables.size(); ++u) {
      HBSTMatchable* matchable = new HBSTMatchable(landmark, landmark->_descriptors[u], _identifier);
      matchables[u]            = matchable;
      landmark->_appearance_map.insert(std::make_pair(matchable, matchable));
    }
    landmark->_descriptors.clear();
    landmark->setIsCurrentlyTracked(false);
    landmark->_local_maps.insert(this);

    //ds create a landmark snapshot and add it to the local map
    const PointCoordinates coordinates_in_local_map = world_to_local_map*landmark->coordinates();
    _landmark_states.insert(std::make_pair(landmark->identifier(), Closure::LandmarkState(landmark, coordinates_in_local_map)));

    //ds we're only interested in the appearances generated in this local map
    _appearances.insert(_appearances.end(), matchables.begin(), matchables.end());
  }

   //ds set proper identity transform for keyframe (above loop might cause numerical imprecision)
   _keyframe->setRobotToLocalMap(TransformMatrix3D::Identity());

   //ds check if we have to sparsify the landmarks TODO implement, check how to trim appearance vector as well
   if (_landmark_states.size() > maximum_number_of_landmarks) {
     LOG_INFO(std::cerr << "LocalMap::finalize|" << _identifier << "|pruning landmarks from: "
                        << _landmark_states.size() << " to: " << maximum_number_of_landmarks << std::endl)

     //ds TODO free unused landmark states
   } else if (_landmark_states.size() < _parameters->minimum_number_of_landmarks) {
     LOG_WARNING(std::cerr << "LocalMap::finalize|creating local map with low landmark number: "
                           << _landmark_states.size() << std::endl)
   }
   LOG_INFO(std::cerr << "LocalMap::finalize|" << _identifier << "|completed local map with #frames: " << _frames.size()
                                                              << " #landmarks: " << _landmark_states.size()
                                                              << " #appearances: " << _appearances.size() << std::endl)
}

void LocalMap::replace(Landmark* landmark_old_, Landmark* landmark_new_) {

  //ds remove the old landmark from the local map and check for failure
  if (_landmark_states.erase(landmark_old_->identifier()) != 1) {
    LOG_WARNING(std::cerr << "LocalMap::replace|" << _identifier << "|unable to erase old landmark with ID: " << landmark_old_->identifier() << std::endl)
  }

  //ds look if the new landmark is already present (can happen through merging)
  Closure::LandmarkStateMap::iterator iterator = _landmark_states.find(landmark_new_->identifier());
  if (iterator != _landmark_states.end()) {

    //ds update the entry
    iterator->second.coordinates_in_local_map = _keyframe->worldToRobot()*landmark_new_->coordinates();
  } else {

    //ds create a new entry with updated landmark coordinates
    _landmark_states.insert(std::make_pair(landmark_new_->identifier(), Closure::LandmarkState(landmark_new_, _keyframe->worldToRobot()*landmark_new_->coordinates())));
  }
}

void LocalMap::updateLandmarksUntracked() {

  //ds reassign landmarks incrementally to buffer while skipping the ones to remove
  Count number_of_landmarks_to_keep = 0;
  for (Landmark* landmark: _landmarks_untracked) {

    //ds keep only untracked landmarks
    if (!landmark->isCurrentlyTracked()) {
      _landmarks_untracked[number_of_landmarks_to_keep] = landmark;
      ++number_of_landmarks_to_keep;
    }
  }

  //ds shrink untracked buffer to the remaining number of landmarks
  assert(number_of_landmarks_to_keep <= _landmarks_untracked.size());
  _landmarks_untracked.resize(number_of_landmarks_to_keep);
}

void LocalMap::setRobotToWorld(const TransformMatrix3D& robot_to_world_, const bool update_landmark_world_coordinates_) {

  //ds update frame poses for all contained frames
  for (Frame* frame: _frames) {
    frame->setRobotToWorld(robot_to_world_*frame->robotToLocalMap(), false);
  }

  //ds update landmark world coordinates according to this local map estimate
  if (update_landmark_world_coordinates_) {
    for (Closure::LandmarkStateMapElement& element: _landmark_states) {
      element.second.landmark->setCoordinates(robot_to_world_*element.second.coordinates_in_local_map);
    }
  }
}

void LocalMap::update(const LandmarkPointerVector& landmarks_untracked_) {

  //ds create a deep copy
  _landmarks_untracked = landmarks_untracked_;
  LOG_DEBUG(std::cerr << "LocalMap::update|landmarks tracked: " << _landmarks_tracked.size() << std::endl)
  LOG_DEBUG(std::cerr << "LocalMap::update|landmarks untracked: " << _landmarks_untracked.size() << std::endl)

  //ds populate data vector for KD tree creation
  srrg_core::KDTree<real, 3>::VectorTDVector landmark_coordinates;
  landmark_coordinates.reserve(_landmarks_tracked.size()+_landmarks_untracked.size());
  for (const Landmark* landmark: _landmarks_tracked) {
    assert(landmark->isCurrentlyTracked());
    landmark_coordinates.emplace_back(landmark->coordinates());
  }
  for (const Landmark* landmark: _landmarks_untracked) {
    assert(!landmark->isCurrentlyTracked());
    landmark_coordinates.emplace_back(landmark->coordinates());
  }
  assert(landmark_coordinates.size() == _landmarks_tracked.size()+_landmarks_untracked.size());

  //ds if there are no landmarks available
  if (landmark_coordinates.empty()) {

    //ds disable the database
    _database_landmark_coordinates = nullptr;
  } else {

    //ds create new KD tree for the current landmark coordinates (TODO use c++14)
    _database_landmark_coordinates = std::unique_ptr<srrg_core::KDTree<real, 3>>(new srrg_core::KDTree<real, 3>(landmark_coordinates, 0.1 /*leaf range*/));
  }
}

Landmark* LocalMap::getClosestLandmark(const Vector3& coordinates_in_world_,
                                       const real& maximum_distance_meters_,
                                       Index& index_landmark_) {
  if (!_database_landmark_coordinates) {
    return nullptr;
  }
  assert(_database_landmark_coordinates->sanityCheck());

  //ds query KD tree for closest landmark based on coordinates in world frame
  Vector3 coordinates_in_world_NN;
  int index = 0;
  const real distance_meters = _database_landmark_coordinates->findNeighbor(coordinates_in_world_NN, index, coordinates_in_world_, maximum_distance_meters_);
  if (distance_meters > 0) {
    if (static_cast<LandmarkPointerVector::size_type>(index) < _landmarks_tracked.size()) {
      index_landmark_ = index;
      assert(_landmarks_tracked[index_landmark_]->isCurrentlyTracked());
      return _landmarks_tracked[index_landmark_];
    } else {
      index_landmark_ = index-_landmarks_tracked.size();
      assert(!_landmarks_untracked[index_landmark_]->isCurrentlyTracked());
      return _landmarks_untracked[index_landmark_];
    }
  } else {
    return nullptr;
  }
}
}
