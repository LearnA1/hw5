/*
 * STUDENT CODE - OPTIONAL - EDIT, REPLACE, OR DELETE
 */

#pragma once

#include <vector>

#include "mothership.h"

class SeafloorSurvey
{
public:
  void recordDebris(Location location);
  int getSignalStrength(Location location, int robotCount) const;

  // bool hasDebris() const; // EXAMPLE

private:
  std::unordered_map<int, std::vector<int>> debrisByRobot; // TOY APPROACH

  // int discoveriesRecorded = 0; // EXAMPLE
  int countNearbyDebris(int robot, int segment) const;
};
