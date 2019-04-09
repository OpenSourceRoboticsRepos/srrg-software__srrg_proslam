#include "local_map.h"

namespace proslam {

Count LocalMap::_instances = 0;

LocalMap::LocalMap(Frame* frame_, const LocalMapParameters* parameters_):_identifier(_instances),
                                                                         _root(this),
                                                                         _previous(nullptr),
                                                                         _keyframe(frame_),
                                                                         _parameters(parameters_) {
  assert(frame_);
  ++_instances;

  clear();
  frame_->setLocalMap(this);
  _frames.push_back(frame_);
  _keyframe->setIsKeyframe(true);
}

LocalMap::LocalMap(Frame* frame_,
                   const LocalMapParameters* parameters_,
                   LocalMap* local_map_root_,
                   LocalMap* local_map_previous_): LocalMap(frame_, parameters_) {
  _root = local_map_root_;
  _previous = local_map_previous_;

  //ds link the preceeding local map to this one
  _previous->setNext(this);

  //ds define local map position relative in the world based on the key frame
//  const TransformMatrix3D& world_to_local_map = _keyframe->worldToRobot();

  //ds keep track of added landmarks in order to add them only once
  std::set<Identifier> landmarks_added;

  //ds preallocate bookkeeping with maximum allowed landmarks
  const Count maximum_number_of_landmarks = _parameters->maximum_number_of_landmarks;

//  //ds create item context for this local map: loop over all frames
//  for (Frame* frame: frames_) {
//    const TransformMatrix3D& robot_to_local_map = world_to_local_map*frame->robotToWorld();
//    frame->setLocalMap(this);
//    frame->setRobotToLocalMap(robot_to_local_map);
//
//    //ds for all framepoints in this frame
//    for (FramePoint* frame_point: frame->points()) {
//
//      //ds check for landmark
//      Landmark* landmark = frame_point->landmark();
//
//      //ds if we have a landmark and it has not been added yet
//      if (landmark && landmarks_added.count(landmark->identifier()) == 0) {
//
//        //ds create HBST matchables based on available landmark descriptors TODO move this operation into a method of the landmark
//        HBSTTree::MatchableVector matchables(landmark->_descriptors.size());
//        for (Count u = 0; u < matchables.size(); ++u) {
//          HBSTMatchable* matchable = new HBSTMatchable(landmark, landmark->_descriptors[u], _identifier);
//          matchables[u]            = matchable;
//          landmark->_appearance_map.insert(std::make_pair(matchable, matchable));
//        }
//        landmark->_descriptors.clear();
//        landmark->_local_maps.insert(this);
//
//        //ds create a landmark snapshot and add it to the local map
//        const PointCoordinates coordinates_in_local_map = world_to_local_map*landmark->coordinates();
//        _landmarks.insert(std::make_pair(landmark->identifier(), Closure::LandmarkState(landmark, coordinates_in_local_map)));
//
//        //ds we're only interested in the appearances generated in this local map
//        _appearances.insert(_appearances.end(), matchables.begin(), matchables.end());
//
//        //ds block further additions of this landmark
//        landmarks_added.insert(landmark->identifier());
//      }
//    }
//  }

  //ds set proper identity transform for keyframe (above loop might cause numerical imprecision)
  _keyframe->setRobotToLocalMap(TransformMatrix3D::Identity());

  //ds check if we have to sparsify the landmarks TODO implement, check how to trim appearance vector as well
  if (_landmarks.size() > maximum_number_of_landmarks) {
    LOG_INFO(std::cerr << "LocalMap::LocalMap|" << _identifier
                       << "|pruning landmarks from: " << landmarks_added.size() << " to: " << maximum_number_of_landmarks << std::endl)

    //ds TODO free unused landmark states
  }

  //ds check for low item counts
  if (_parameters->minimum_number_of_landmarks > _previous->landmarksTracked().size()) {
    LOG_WARNING(std::cerr << "LocalMap::LocalMap|creating local map with low landmark number: " << _previous->landmarksTracked().size() << std::endl)
  }
}

LocalMap::~LocalMap() {
  clear();
}

void LocalMap::clear() {
  _landmarks.clear();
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

void LocalMap::replace(Landmark* landmark_old_, Landmark* landmark_new_) {

  //ds remove the old landmark from the local map and check for failure
  if (_landmarks.erase(landmark_old_->identifier()) != 1) {
    LOG_WARNING(std::cerr << "LocalMap::replace|" << _identifier << "|unable to erase old landmark with ID: " << landmark_old_->identifier() << std::endl)
  }

  //ds look if the new landmark is already present (can happen through merging)
  Closure::LandmarkStateMap::iterator iterator = _landmarks.find(landmark_new_->identifier());
  if (iterator != _landmarks.end()) {

    //ds update the entry
    iterator->second.coordinates_in_local_map = _keyframe->worldToRobot()*landmark_new_->coordinates();
  } else {

    //ds create a new entry with updated landmark coordinates
    _landmarks.insert(std::make_pair(landmark_new_->identifier(), Closure::LandmarkState(landmark_new_, _keyframe->worldToRobot()*landmark_new_->coordinates())));
  }
}

void LocalMap::removeLandmarksUntracked(const std::unordered_set<Index> indices_landmarks_) {
  assert(indices_landmarks_.size() <= _landmarks_untracked.size());

  //ds reassign landmarks incrementally to buffer while skipping the ones to remove
  Count number_of_landmarks_to_keep = 0;
  for (Index i = 0; i < _landmarks_untracked.size(); ++i) {
    if (indices_landmarks_.count(i) == 0) {
      _landmarks_untracked[number_of_landmarks_to_keep] = _landmarks_untracked[i];
      ++number_of_landmarks_to_keep;
    }
  }

  //ds shrink untracked buffer to the remaining number of landmarks
  assert(number_of_landmarks_to_keep == _landmarks_untracked.size()-indices_landmarks_.size());
  _landmarks_untracked.resize(number_of_landmarks_to_keep);
}

void LocalMap::setRobotToWorld(const TransformMatrix3D& robot_to_world_, const bool update_landmark_world_coordinates_) {

  //ds update frame poses for all contained frames
  for (Frame* frame: _frames) {
    frame->setRobotToWorld(robot_to_world_*frame->robotToLocalMap(), false);
  }

  //ds update landmark world coordinates according to this local map estimate
  if (update_landmark_world_coordinates_) {
    for (Closure::LandmarkStateMapElement& element: _landmarks) {
      element.second.landmark->setCoordinates(robot_to_world_*element.second.coordinates_in_local_map);
    }
  }
}

void LocalMap::update(const LandmarkPointerVector& landmarks_untracked_) {
  _landmarks_untracked = std::move(landmarks_untracked_);
  LOG_DEBUG(std::cerr << "LocalMap::update|landmarks tracked: " << _landmarks_tracked.size() << std::endl)
  LOG_DEBUG(std::cerr << "LocalMap::update|landmarks untracked: " << _landmarks_untracked.size() << std::endl)

  //ds populate data vector for KD tree creation
  srrg_core::KDTree<real, 3>::VectorTDVector landmark_coordinates;
  landmark_coordinates.reserve(_landmarks_tracked.size()+_landmarks_untracked.size());
  for (const Landmark* landmark: _landmarks_tracked) {
    landmark_coordinates.emplace_back(landmark->coordinates());
  }
  for (const Landmark* landmark: _landmarks_untracked) {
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
      return _landmarks_tracked[index_landmark_];
    } else {
      index_landmark_ = index-_landmarks_tracked.size();
      return _landmarks_untracked[index_landmark_];
    }
  } else {
    return nullptr;
  }
}
}
