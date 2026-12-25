/******************************************************************************
Copyright (c) 2021, Farbod Farshidian. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

 * Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

 * Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

 * Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
******************************************************************************/

#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include "legged_interface/constraint/SwingTrajectoryPlanner.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <ocs2_core/misc/Lookup.h>

#include <ocs2_legged_robot/gait/MotionPhaseDefinition.h>

namespace ocs2 {
namespace legged_robot {

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
SwingTrajectoryPlanner::SwingTrajectoryPlanner(Config config, size_t numFeet) : config_(std::move(config)), numFeet_(numFeet) {
  if (!std::isfinite(config_.descentEasing) || config_.descentEasing < 0.0 || config_.descentEasing > 1.0 ||
      (config_.descentEasing > 0.0 && config_.touchDownVelocity != 0.0)) {
    throw std::invalid_argument("descentEasing must be in [0,1] and requires zero touchdown velocity when enabled");
  }
  const auto apex = config_.softLandingApexPhase;
  if (config_.slowApproach && apex == 0.) {
    throw std::invalid_argument("slowApproach requires softLandingApexPhase");
  }
  if (apex != 0. && (!(apex >= .40 && apex <= .50) || config_.descentEasing != 0. || config_.touchDownVelocity != 0.)) {
    throw std::invalid_argument("softLandingApexPhase requires [0.40,0.50], descentEasing=0 and touchDownVelocity=0");
  }
}

SwingTrajectoryPlanner::HeightTrajectory::HeightTrajectory(CubicSpline::Node start, scalar_t peak,
                                                           CubicSpline::Node finish, scalar_t apexPhase)
    : apexTime(apexPhase == 0. ? .5 * (start.time + finish.time) : start.time + apexPhase * (finish.time - start.time)),
      endTime(finish.time),
      endHeight(finish.position),
      descentHeight(peak - finish.position),
      rise(start, CubicSpline::Node{apexTime, peak, 0.}),
      fall(CubicSpline::Node{apexTime, peak, 0.}, finish) {}

namespace {
// Normalized downward speed and its integral share one profile. All times
// are fractions of the actual descent, including shortened swing phases.
// The initial slope matches the rising cubic's apex acceleration for the
// default 150 mm lift, 100 ms rise, 150 ms descent and 0.05 m/s lift-off.
std::pair<scalar_t, scalar_t> approachGapAndSpeed(scalar_t remaining) {
  constexpr scalar_t ramp = .18, brake = .36, approach = .56;
  constexpr scalar_t initialSlope = 13.4, slow = .75;
  constexpr scalar_t tail = 1. - approach, blend = approach - brake;
  // Unit area fixes the touchdown height. The last velocity polynomial
  // integrates to 2/5 and both joins of the braking segment have zero slope.
  constexpr scalar_t peak = (1. - slow * (.5 * blend + .4 * tail) - initialSlope * ramp * ramp / 12.) /
                            (brake - .5 * ramp + .5 * blend);
  const scalar_t x = 1. - remaining;
  if (x < ramp) {
    const scalar_t u = x / ramp;
    const scalar_t speed = peak * u * u * (3. - 2. * u) + initialSlope * ramp * u * (1. - u) * (1. - u);
    const scalar_t area = peak * u * u * u * (1. - .5 * u) +
                          initialSlope * ramp * u * u * (.5 - (2. / 3.) * u + .25 * u * u);
    return {1. - ramp * area, speed};
  }
  constexpr scalar_t lowGap = .4 * tail * slow;
  if (x < brake) return {lowGap + .5 * blend * (peak + slow) + (brake - x) * peak, peak};
  if (x < approach) {
    const scalar_t u = (approach - x) / blend;
    return {lowGap + blend * u * (slow + (peak - slow) * u * u * (1. - .5 * u)),
            slow + (peak - slow) * u * u * (3. - 2. * u)};
  }
  // Evaluate from the landing plane to avoid cancellation near touchdown.
  const scalar_t r = remaining / tail;
  return {tail * slow * r * r * r * r * (1. - .6 * r), slow * r * r * r * (4. - 3. * r)};
}
}  // namespace

std::pair<scalar_t, scalar_t> SwingTrajectoryPlanner::HeightTrajectory::sample(scalar_t time, const Config& config) const {
  if (time < apexTime) return {rise.position(time), rise.velocity(time)};
  const scalar_t duration = endTime - apexTime;
  if (config.softLandingApexPhase > 0.) {
    const scalar_t r = std::clamp((endTime - time) / duration, 0., 1.);
    if (config.slowApproach) {
      const auto [gap, speed] = approachGapAndSpeed(r);
      return {endHeight + descentHeight * gap, -descentHeight * speed / duration};
    }
    // Square the remaining cubic height, not its world coordinate. On
    // approach the gap is O(t_remaining^4), with zero velocity and
    // acceleration at touchdown. Keep nonzero terrain heights unchanged.
    const scalar_t gap = r * r * (3. - 2. * r);
    return {endHeight + descentHeight * gap * gap, -12. * descentHeight * gap * r * (1. - r) / duration};
  }
  // Existing tasks use two cubics, optionally with a descent time map.
  const auto easing = config.descentEasing;
  if (easing == 0. || time >= endTime) return {fall.position(time), fall.velocity(time)};
  const scalar_t x = (time - apexTime) / duration;
  const scalar_t warped = time + duration * easing * x * x * (1. - x);
  return {fall.position(warped), fall.velocity(warped) * (1. + easing * x * (2. - 3. * x))};
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
scalar_t SwingTrajectoryPlanner::getZvelocityConstraint(size_t leg, scalar_t time) const {
  const auto index = lookup::findIndexInTimeArray(feetHeightTrajectoriesEvents_[leg], time);
  const auto& trajectory = feetHeightTrajectories_[leg][index];
  return trajectory.sample(time, config_).second;
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
scalar_t SwingTrajectoryPlanner::getZpositionConstraint(size_t leg, scalar_t time) const {
  const auto index = lookup::findIndexInTimeArray(feetHeightTrajectoriesEvents_[leg], time);
  const auto& trajectory = feetHeightTrajectories_[leg][index];
  return trajectory.sample(time, config_).first;
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void SwingTrajectoryPlanner::update(const ModeSchedule& modeSchedule, scalar_t terrainHeight) {
  const scalar_array_t terrainHeightSequence(modeSchedule.modeSequence.size(), terrainHeight);
  feet_array_t<scalar_array_t> liftOffHeightSequence;
  liftOffHeightSequence.fill(terrainHeightSequence);
  feet_array_t<scalar_array_t> touchDownHeightSequence;
  touchDownHeightSequence.fill(terrainHeightSequence);
  update(modeSchedule, liftOffHeightSequence, touchDownHeightSequence);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void SwingTrajectoryPlanner::update(const ModeSchedule& modeSchedule, const feet_array_t<scalar_array_t>& liftOffHeightSequence,
                                    const feet_array_t<scalar_array_t>& touchDownHeightSequence) {
  scalar_array_t heightSequence(modeSchedule.modeSequence.size());
  feet_array_t<scalar_array_t> maxHeightSequence;
  for (size_t j = 0; j < numFeet_; j++) {
    for (int p = 0; p < modeSchedule.modeSequence.size(); ++p) {
      heightSequence[p] = std::max(liftOffHeightSequence[j][p], touchDownHeightSequence[j][p]);
    }
    maxHeightSequence[j] = heightSequence;
  }
  update(modeSchedule, liftOffHeightSequence, touchDownHeightSequence, maxHeightSequence);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void SwingTrajectoryPlanner::update(const ModeSchedule& modeSchedule, const feet_array_t<scalar_array_t>& liftOffHeightSequence,
                                    const feet_array_t<scalar_array_t>& touchDownHeightSequence,
                                    const feet_array_t<scalar_array_t>& maxHeightSequence) {
  const auto& modeSequence = modeSchedule.modeSequence;
  const auto& eventTimes = modeSchedule.eventTimes;

  const auto eesContactFlagStocks = extractContactFlags(modeSequence);

  feet_array_t<std::vector<int>> startTimesIndices;
  feet_array_t<std::vector<int>> finalTimesIndices;
  for (size_t leg = 0; leg < numFeet_; leg++) {
    std::tie(startTimesIndices[leg], finalTimesIndices[leg]) = updateFootSchedule(eesContactFlagStocks[leg]);
  }

  for (size_t j = 0; j < numFeet_; j++) {
    feetHeightTrajectories_[j].clear();
    feetHeightTrajectories_[j].reserve(modeSequence.size());
    for (int p = 0; p < modeSequence.size(); ++p) {
      if (!eesContactFlagStocks[j][p]) {  // for a swing leg
        const int swingStartIndex = startTimesIndices[j][p];
        const int swingFinalIndex = finalTimesIndices[j][p];
        checkThatIndicesAreValid(j, p, swingStartIndex, swingFinalIndex, modeSequence);

        const scalar_t swingStartTime = eventTimes[swingStartIndex];
        const scalar_t swingFinalTime = eventTimes[swingFinalIndex];

        const scalar_t scaling = swingTrajectoryScaling(swingStartTime, swingFinalTime, config_.swingTimeScale);

        const CubicSpline::Node liftOff{swingStartTime, liftOffHeightSequence[j][p], scaling * config_.liftOffVelocity};
        const CubicSpline::Node touchDown{swingFinalTime, touchDownHeightSequence[j][p], scaling * config_.touchDownVelocity};
        const scalar_t midHeight = maxHeightSequence[j][p] + scaling * config_.swingHeight;
        feetHeightTrajectories_[j].emplace_back(liftOff, midHeight, touchDown, config_.softLandingApexPhase);
      } else {  // for a stance leg
        // Note: setting the time here arbitrarily to 0.0 -> 1.0 makes the assert in CubicSpline fail
        const CubicSpline::Node liftOff{0.0, liftOffHeightSequence[j][p], 0.0};
        const CubicSpline::Node touchDown{1.0, liftOffHeightSequence[j][p], 0.0};
        feetHeightTrajectories_[j].emplace_back(liftOff, liftOffHeightSequence[j][p], touchDown);
      }
    }
    feetHeightTrajectoriesEvents_[j] = eventTimes;
  }
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
std::pair<std::vector<int>, std::vector<int>> SwingTrajectoryPlanner::updateFootSchedule(const std::vector<bool>& contactFlagStock) {
  const size_t numPhases = contactFlagStock.size();

  std::vector<int> startTimeIndexStock(numPhases, 0);
  std::vector<int> finalTimeIndexStock(numPhases, 0);

  // find the startTime and finalTime indices for swing feet
  for (size_t i = 0; i < numPhases; i++) {
    if (!contactFlagStock[i]) {
      std::tie(startTimeIndexStock[i], finalTimeIndexStock[i]) = findIndex(i, contactFlagStock);
    }
  }
  return {startTimeIndexStock, finalTimeIndexStock};
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
feet_array_t<std::vector<bool>> SwingTrajectoryPlanner::extractContactFlags(const std::vector<size_t>& phaseIDsStock) const {
  const size_t numPhases = phaseIDsStock.size();

  feet_array_t<std::vector<bool>> contactFlagStock;
  std::fill(contactFlagStock.begin(), contactFlagStock.end(), std::vector<bool>(numPhases));

  for (size_t i = 0; i < numPhases; i++) {
    const auto contactFlag = modeNumber2StanceLeg(phaseIDsStock[i]);
    for (size_t j = 0; j < numFeet_; j++) {
      contactFlagStock[j][i] = contactFlag[j];
    }
  }
  return contactFlagStock;
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
std::pair<int, int> SwingTrajectoryPlanner::findIndex(size_t index, const std::vector<bool>& contactFlagStock) {
  const size_t numPhases = contactFlagStock.size();

  // skip if it is a stance leg
  if (contactFlagStock[index]) {
    return {0, 0};
  }

  // find the starting time
  int startTimesIndex = -1;
  for (int ip = index - 1; ip >= 0; ip--) {
    if (contactFlagStock[ip]) {
      startTimesIndex = ip;
      break;
    }
  }

  // find the final time
  int finalTimesIndex = numPhases - 1;
  for (size_t ip = index + 1; ip < numPhases; ip++) {
    if (contactFlagStock[ip]) {
      finalTimesIndex = ip - 1;
      break;
    }
  }

  return {startTimesIndex, finalTimesIndex};
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void SwingTrajectoryPlanner::checkThatIndicesAreValid(int leg, int index, int startIndex, int finalIndex,
                                                      const std::vector<size_t>& phaseIDsStock) {
  const size_t numSubsystems = phaseIDsStock.size();
  if (startIndex < 0) {
    std::cerr << "Subsystem: " << index << " out of " << numSubsystems - 1 << std::endl;
    for (size_t i = 0; i < numSubsystems; i++) {
      std::cerr << "[" << i << "]: " << phaseIDsStock[i] << ",  ";
    }
    std::cerr << std::endl;

    throw std::runtime_error("The time of take-off for the first swing of the EE with ID " + std::to_string(leg) + " is not defined.");
  }
  if (finalIndex >= numSubsystems - 1) {
    std::cerr << "Subsystem: " << index << " out of " << numSubsystems - 1 << std::endl;
    for (size_t i = 0; i < numSubsystems; i++) {
      std::cerr << "[" << i << "]: " << phaseIDsStock[i] << ",  ";
    }
    std::cerr << std::endl;

    throw std::runtime_error("The time of touch-down for the last swing of the EE with ID " + std::to_string(leg) + " is not defined.");
  }
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
scalar_t SwingTrajectoryPlanner::swingTrajectoryScaling(scalar_t startTime, scalar_t finalTime, scalar_t swingTimeScale) {
  return std::min(1.0, (finalTime - startTime) / swingTimeScale);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
SwingTrajectoryPlanner::Config loadSwingTrajectorySettings(const std::string& fileName, const std::string& fieldName, bool verbose) {
  boost::property_tree::ptree pt;
  boost::property_tree::read_info(fileName, pt);

  if (verbose) {
    std::cerr << "\n #### Swing Trajectory Config:";
    std::cerr << "\n #### =============================================================================\n";
  }

  SwingTrajectoryPlanner::Config config;
  const std::string prefix = fieldName + ".";

  loadData::loadPtreeValue(pt, config.liftOffVelocity, prefix + "liftOffVelocity", verbose);
  loadData::loadPtreeValue(pt, config.touchDownVelocity, prefix + "touchDownVelocity", verbose);
  loadData::loadPtreeValue(pt, config.swingHeight, prefix + "swingHeight", verbose);
  loadData::loadPtreeValue(pt, config.swingTimeScale, prefix + "swingTimeScale", verbose);
  if (pt.get_child_optional(prefix + "descentEasing")) {
    config.descentEasing = pt.get<scalar_t>(prefix + "descentEasing");
  }
  if (pt.get_child_optional(prefix + "softLandingApexPhase")) {
    config.softLandingApexPhase = pt.get<scalar_t>(prefix + "softLandingApexPhase");
  }

  if (pt.get_child_optional(prefix + "slowApproach")) {
    config.slowApproach = pt.get<bool>(prefix + "slowApproach");
  }

  if (verbose) {
    std::cerr << " #### =============================================================================" << std::endl;
  }

  return config;
}

}  // namespace legged_robot
}  // namespace ocs2
