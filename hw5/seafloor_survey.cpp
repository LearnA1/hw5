/*
 * STUDENT CODE - OPTIONAL - EDIT, REPLACE, OR DELETE
 */

#include "seafloor_survey.h"
#include <algorithm>

void SeafloorSurvey::recordDebris(Location location)
{
  /* TOY APPROACH*/
  std::vector<int>& segments = debrisByRobot[location.robot];

  if (segments.empty() || segments.back() != location.segment){
    segments.push_back(location.segment);
  }
}

int SeafloorSurvey::countNearbyDebris(int robot, int segment) const
{
  auto it = debrisByRobot.find(robot);

  if(it == debrisByRobot.end()){
    return 0;
  }
  const std::vector<int>& segments = it->second;

  auto first = std::lower_bound(segments.begin(), segments.end(), segment - SIGNAL_RANGE);

  auto last = std::upper_bound(segments.begin(), segments.end(), segment + SIGNAL_RANGE);

  return static_cast<int>(last - first);
}

int SeafloorSurvey::getSignalStrength(Location location, int robotCount) const{
  if (robotCount <= 0){
    return 0;
  }
  int strength = countNearbyDebris(location.robot, location.segment);
  int left = (location.robot + robotCount - 1) % robotCount;
  int right = (location.robot + 1) % robotCount;

  if (left != location.robot){
    strength += countNearbyDebris(left, location.segment);
  }
  if (right != location.robot && right != left){
    strength += countNearbyDebris(right, location.segment);
  }
  return strength;
}

/* EXAMPLE
bool SeafloorSurvey::hasDebris() const
{
  return !debrisLocations.empty();
}
*/