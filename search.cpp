/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"

#include <algorithm>
#include <set>
#include <utility>
#include <vector>

Search::Search(Mothership &mothership)
    : mothership(mothership)
// , robotSelector(mothership, seafloorSurvey) /* EXAMPLE
{
}

SearchResult Search::findShipwreck()
{
  /* TOY APPROACH - Depth First Search - (CHANGE OR REPLACE) */
  const int robotCount = mothership.getRobotCount();
  if (robotCount <= 0){
    return SearchResult{false, Location{}};
  }
  std::vector<int> positions(robotCount);
  std::vector<int> limits(robotCount, TETHER_LENGTH);

  const std::vector<Location> &abysses = mothership.getAbysses();

  for (const Location &abyss : abysses){
    limits[abyss.robot] = std::min(limits[abyss.robot], abyss.segment -1);
  }
  std::set<std::pair<long long, int>> candidates;
  std::vector<long long> scores(robotCount);

  for (int robot = 0; robot < robotCount; ++robot){
    positions[robot] = mothership.getRobotPosition(robot);

    int signal = seafloorSurvey.getSignalStrength(Location{robot, positions[robot]}, robotCount);

    scores[robot] = static_cast<long long>(positions[robot]) - (static_cast<long long>(TETHER_LENGTH) + 1) * signal;

    if (positions[robot] < limits[robot]){
      candidates.insert(std::make_pair(scores[robot], robot));
    }
  }
  while (!candidates.empty()){
    int robot = candidates.begin()->second;
    int activeRobot = mothership.getActiveRobot();

    if (activeRobot >= 0 && activeRobot < robotCount){
      if (positions[activeRobot] < limits[activeRobot] && scores[activeRobot] <= candidates.begin()->first + SWITCH_COST)
      {
        robot = activeRobot;
      }
    }
    if (mothership.getActiveRobot() != robot){
      mothership.switchToRobot(robot);
    }
    int segmentsDriven = 0;
    DriveResult result{0, DriveStopReason::DriveLimitReached};

    while (segmentsDriven < 1000 && positions[robot] < limits[robot]){
      int safeDistance = limits[robot] - positions[robot];
      int remainingDistance = 1000 - segmentsDriven;

      int driveDistance = std::min(MAX_SEGMENTS_PER_DRIVE, std::min(safeDistance, remainingDistance));

      result = mothership.driveActiveRobot(driveDistance);
      positions[robot] = mothership.getRobotPosition(robot);
      segmentsDriven += result.segmentsMoved;

      if (result.reason != DriveStopReason::DriveLimitReached){
        break;
      }
    }

    if (result.reason == DriveStopReason::ShipwreckFound){
      return SearchResult{true, Location{robot, positions[robot]}};
    }
    bool foundDebris = result.reason == DriveStopReason::DebrisFound;

    if (foundDebris){
      seafloorSurvey.recordDebris(Location{robot, positions[robot]});

    }

    int affected[3] = {robot, (robot + robotCount -1) % robotCount, (robot + 1) % robotCount};

    int affectedCount;

    if (foundDebris){
      affectedCount = 3;
    }
    else{
      affectedCount = 1;
    }

    for (int index = 0; index < affectedCount; ++index){
      int current = affected[index];

      bool alreadyUpdated = false;

      for (int previous = 0; previous < index; ++previous){
        if (affected[previous] == current){
          alreadyUpdated = true;
          break;
        }
      }

      if (alreadyUpdated){
        continue;
      }
      candidates.erase(std::make_pair(scores[current], current));

      if (positions[current] >= limits[current]){
        continue;
      }

      int signal = seafloorSurvey.getSignalStrength(Location{current, positions[current]}, robotCount);

      scores[current] = static_cast<long long>(positions[current]) - (static_cast<long long>(TETHER_LENGTH) +1) * signal;

      candidates.insert(std::make_pair(scores[current], current));
    }
    }
  return SearchResult{false, Location{}};
}
