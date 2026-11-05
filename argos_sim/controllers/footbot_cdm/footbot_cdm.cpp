#include "footbot_cdm.h"
#include <cmath>
#include <argos3/core/utility/configuration/argos_configuration.h>
#include <argos3/core/utility/math/vector2.h>
#include <argos3/core/utility/logging/argos_log.h>

CFootBotCDM::SDiffusionParams::SDiffusionParams()
    : goStraightAngleRange(CRadians(-1.0f), CRadians(1.0f)) {}

void CFootBotCDM::SDiffusionParams::Init(TConfigurationNode &node) {
   try {
      // Read the straight-ahead range and convert it to radians.
      CRange<CDegrees> straightAngleRangeDegrees(CDegrees(-10.0f), CDegrees(10.0f));
      GetNodeAttribute(node, "go_straight_angle_range", straightAngleRangeDegrees);
      goStraightAngleRange.Set(ToRadians(straightAngleRangeDegrees.GetMin()),
                               ToRadians(straightAngleRangeDegrees.GetMax()));
      GetNodeAttribute(node, "delta", delta);
   } catch (CARGoSException &ex) {
      THROW_ARGOSEXCEPTION_NESTED("Error initializing controller diffusion parameters.", ex);
   }
}

void CFootBotCDM::SWheelTurningParams::Init(TConfigurationNode &node) {
   try {
      // Load the turning thresholds and maximum speed.
      turningMechanism = NO_TURN;
      CDegrees angle;
      GetNodeAttribute(node, "hard_turn_angle_threshold", angle);
      hardTurnOnAngleThreshold = ToRadians(angle);
      GetNodeAttribute(node, "soft_turn_angle_threshold", angle);
      softTurnOnAngleThreshold = ToRadians(angle);
      GetNodeAttribute(node, "no_turn_angle_threshold", angle);
      noTurnAngleThreshold = ToRadians(angle);
      GetNodeAttribute(node, "max_speed", maxSpeed);
   } catch (CARGoSException &ex) {
      THROW_ARGOSEXCEPTION_NESTED("Error initializing controller wheel turning parameters.", ex);
   }
}

CFootBotCDM::SStateData::SStateData() : robotIdRange(1, 255), probabilityRange(0.0f, 1.0f) {}

void CFootBotCDM::SStateData::Init(TConfigurationNode &node) {
   try {
      GetNodeAttribute(node, "num_brain", identityCount);
      GetNodeAttribute(node, "mean_exploration_time", meanExplorationTime);
      GetNodeAttribute(node, "mean_dissemination_time", meanDisseminationTime);
      GetNodeAttribute(node, "sensor_noise", sensorNoise);
      GetNodeAttribute(node, "communication_noise", communicationNoise);
   } catch (CARGoSException &ex) {
      THROW_ARGOSEXCEPTION_NESTED("Error initializing controller state parameters.", ex);
   }
}

void CFootBotCDM::SStateData::Reset() {}

CFootBotCDM::CFootBotCDM()
    : m_wheels(NULL), m_leds(NULL), m_rangeAndBearingActuator(NULL), m_rangeAndBearingSensor(NULL),
      m_proximitySensor(NULL), m_lightSensor(NULL), m_groundSensor(NULL), m_rng(NULL) {}

void CFootBotCDM::Init(TConfigurationNode &node) {
   try {
      // Connect the robot's actuators and sensors.
      m_wheels = GetActuator<CCI_DifferentialSteeringActuator>("differential_steering");
      m_leds = GetActuator<CCI_LEDsActuator>("leds");
      m_rangeAndBearingActuator = GetActuator<CCI_RangeAndBearingActuator>("range_and_bearing");
      m_rangeAndBearingSensor = GetSensor<CCI_RangeAndBearingSensor>("range_and_bearing");
      m_proximitySensor = GetSensor<CCI_FootBotProximitySensor>("footbot_proximity");
      m_lightSensor = GetSensor<CCI_FootBotLightSensor>("footbot_light");
      m_groundSensor = GetSensor<CCI_FootBotMotorGroundSensor>("footbot_motor_ground");

      m_diffusion.Init(GetNode(node, "diffusion"));

      m_wheelTurning.Init(GetNode(node, "wheel_turning"));

      m_state.Init(GetNode(node, "state"));
   } catch (CARGoSException &ex) {
      THROW_ARGOSEXCEPTION_NESTED(
          "Error initializing the foot-bot CDM controller for robot \"" << GetId() << "\"", ex);
   }

   m_rng = CRandom::CreateRNG("argos");
   Reset();
}

void CFootBotCDM::ControlStep() {
   // Observe, communicate, move, and update identities each tick.
   UpdateOpinionLeds();
   const bool isBlack = ReadGroundObservation();
   RecordObservation(isBlack);
   UpdateObservationEntropy();
   ReceiveOpinions();
   RandomWalk();
   UpdateIdentityStates();
   BroadcastOpinion();
   // UpdateIdentityPopulation();
}

void CFootBotCDM::UpdateOpinionLeds() {
   // Display up to 12 identity opinions.
   const int ledCount = 12;
   int opinionCount = (m_state.identityCount > ledCount) ? ledCount : m_state.identityCount;

   for (int i = 0; i < opinionCount; ++i) {
      CColor color = m_state.opinions[i] ? CColor::GREEN : CColor::RED;
      m_leds->SetSingleColor(i, color);
   }
}

bool CFootBotCDM::ReadGroundObservation() {
   const CCI_FootBotMotorGroundSensor::TReadings &groundReadings = m_groundSensor->GetReadings();

   bool isBlack;
   uint8_t blackSensorCount = 0;

   for (int i = 0; i < 4; ++i) {
      blackSensorCount += (groundReadings[i].Value < 0.5f);
   }

   // Use the sensor majority, breaking ties randomly.
   if (blackSensorCount > 2) {
      isBlack = true;
   } else if (blackSensorCount < 2) {
      isBlack = false;
   } else {
      isBlack = (m_rng->Uniform(m_state.probabilityRange) < 0.5f);
   }

   // Flip the observation according to the sensor noise.
   if (m_rng->Uniform(m_state.probabilityRange) < m_state.sensorNoise) {
      isBlack = !isBlack;
   }
   return isBlack;
}

void CFootBotCDM::RecordObservation(bool isBlack) {
   // Only exploring identities collect observations.
   for (int identityIndex = 0; identityIndex < m_state.identityCount; ++identityIndex) {
      if (m_state.exploringStates[identityIndex]) {
         if (isBlack) {
            m_state.blackObservationCounts[identityIndex]++;
         } else {
            m_state.whiteObservationCounts[identityIndex]++;
         }
      }
   }

   // Track overall observations and colour transitions.
   if (isBlack) {
      m_blackCount++;
   } else {
      m_whiteCount++;
   }
   if (isBlack != m_lastObservation) {
      m_transitionCount++;
   } else {
      m_unchangedCount++;
   }
   if (isBlack && !m_lastObservation) {
      m_whiteToBlackCount++;
   } else if (isBlack && m_lastObservation) {
      m_blackToBlackCount++;
   } else if (!isBlack && !m_lastObservation) {
      m_whiteToWhiteCount++;
   } else if (!isBlack && m_lastObservation) {
      m_blackToWhiteCount++;
   }

   m_lastObservation = isBlack;
}

void CFootBotCDM::UpdateObservationEntropy() {
   // Measure transition uncertainty, weighted by the previous colour.
   double totalW = m_whiteToBlackCount + m_whiteToWhiteCount;
   double totalB = m_blackToBlackCount + m_blackToWhiteCount;
   double total = totalW + totalB;

   m_entropy = 0.0;

   if (totalW > 0) {
      double pW = totalW / total;
      double pWB = (double)m_whiteToBlackCount / totalW;
      double pWW = (double)m_whiteToWhiteCount / totalW;

      if (pWB > 0) {
         m_entropy -= pW * pWB * std::log2(pWB);
      }
      if (pWW > 0) {
         m_entropy -= pW * pWW * std::log2(pWW);
      }
   }

   if (totalB > 0) {
      double pB = totalB / total;
      double pBB = (double)m_blackToBlackCount / totalB;
      double pBW = (double)m_blackToWhiteCount / totalB;

      if (pBB > 0) {
         m_entropy -= pB * pBB * std::log2(pBB);
      }
      if (pBW > 0) {
         m_entropy -= pB * pBW * std::log2(pBW);
      }
   }
}

void CFootBotCDM::ReceiveOpinions() {
   int count0 = 0, count1 = 0;

   // Find the majority opinion among this robot's identities.
   for (int j = 0; j < m_state.identityCount; ++j) {
      if (m_state.opinions[j] == 0) {
         count0++;
      } else {
         count1++;
      }
   }

   int majority = (count1 > count0) ? 1 : 0;

   const CCI_RangeAndBearingSensor::TReadings &packets = m_rangeAndBearingSensor->GetReadings();
   for (size_t i = 0; i < packets.size(); ++i) {
      Real range = packets[i].Range;

      // Add distance noise before checking communication range.
      range += m_rng->Gaussian(0.05f * range);
      if (range < 0.0f) {
         range = 0.0f;
      }

      if (range < 50 && (m_rng->Uniform(m_state.probabilityRange) > m_state.communicationNoise)) {

         if (packets[i].Data[2] != 0) {
            // Store opinions for identities that are disseminating.
            for (int identityIndex = 0; identityIndex < m_state.identityCount; ++identityIndex) {
               if (!m_state.exploringStates[identityIndex]) {
                  bool found = false;
                  uint8_t j;

                  for (j = 0; j <= 1; ++j) {
                     if (m_state.receivedOpinions[identityIndex][j][0] == packets[i].Data[0]) {
                        m_state.receivedOpinions[identityIndex][j][1] = packets[i].Data[1];
                        found = true;
                        break;
                     }
                  }
                  if (!found) {
                     m_state.receivedOpinions[identityIndex]
                                             [m_state.opinionWriteIndices[identityIndex]][0] =
                         packets[i].Data[0];
                     m_state.receivedOpinions[identityIndex]
                                             [m_state.opinionWriteIndices[identityIndex]][1] =
                         packets[i].Data[1];
                     m_state.opinionWriteIndices[identityIndex]++;

                     if (m_state.opinionWriteIndices[identityIndex] > 1) {
                        m_state.opinionWriteIndices[identityIndex] = 0;
                     }
                  }
               }
            }

            // Track distinct robot IDs heard during this period.
            bool foundRobot = false;

            for (int j = 0; j <= m_heardRobotCount; ++j) {
               if (m_heardRobotIds[j] == packets[i].Data[0]) {
                  foundRobot = true;
                  break;
               }
            }
            if (!foundRobot) {
               m_heardRobotIds[m_heardRobotCount] = packets[i].Data[0];
               m_heardRobotCount++;
            }

            // Smooth confidence based on agreement with neighbours.
            double alpha = 0.01;

            if (majority == packets[i].Data[1]) {
               m_convergenceConfidence = (1 - alpha) * m_convergenceConfidence + alpha;
            } else {
               m_convergenceConfidence = (1 - alpha) * m_convergenceConfidence;
            }
         }
      }
   }
}

void CFootBotCDM::UpdateIdentityStates() {
   for (int identityIndex = 0; identityIndex < m_state.identityCount; ++identityIndex) {
      m_state.stateCounters[identityIndex]++;
      if (m_state.exploringStates[identityIndex]) {
         if (m_state.stateCounters[identityIndex] > m_state.explorationDurations[identityIndex]) {
            // Measure how well observations support the current opinion.
            Real quality;
            if (m_state.opinions[identityIndex]) {
               quality = static_cast<Real>(m_state.whiteObservationCounts[identityIndex]) /
                         (m_state.whiteObservationCounts[identityIndex] +
                          m_state.blackObservationCounts[identityIndex]);
            } else {
               quality = static_cast<Real>(m_state.blackObservationCounts[identityIndex]) /
                         (m_state.whiteObservationCounts[identityIndex] +
                          m_state.blackObservationCounts[identityIndex]);
            }

            // Use opinion quality to set the dissemination duration.
            m_state.disseminationDurations[identityIndex] = static_cast<argos::UInt32>(
                m_rng->Exponential(m_state.meanDisseminationTime * quality));
            m_state.stateCounters[identityIndex] = 0;
            m_state.whiteObservationCounts[identityIndex] = 0;
            m_state.blackObservationCounts[identityIndex] = 0;

            m_state.exploringStates[identityIndex] = false;
            m_state.completedPhases[identityIndex]++;
         }
      } else {
         if (m_state.stateCounters[identityIndex] > m_state.disseminationDurations[identityIndex]) {
            // Include the identity's own opinion before choosing an update.
            m_state.receivedOpinions[identityIndex][2][0] = m_robotId;
            m_state.receivedOpinions[identityIndex][2][1] = m_state.opinions[identityIndex];
            m_state.opinionWriteIndices[identityIndex]++;

            if (m_state.receivedOpinions[identityIndex][0][0] != 0 &&
                m_state.receivedOpinions[identityIndex][1][0] != 0) {
               uint32_t selector = (m_rng->Uniform(argos::CRange<argos::UInt32>(0, 3)));
               m_state.opinions[identityIndex] =
                   m_state.receivedOpinions[identityIndex][selector][1];
            } else if (m_state.receivedOpinions[identityIndex][0][0] != 0) {
               if (m_state.receivedOpinions[identityIndex][0][1] !=
                   m_state.receivedOpinions[identityIndex][2][1]) {
                  m_state.opinions[identityIndex] =
                      (m_rng->Uniform(m_state.probabilityRange) < 0.5f);
               }
            }

            // Clear received opinions and begin exploring again.
            for (int i = 0; i < OPINION_BUFFER_CAPACITY; ++i) {
               for (std::size_t j = 0; j < 2; ++j) {
                  m_state.receivedOpinions[identityIndex][i][j] = 0;
               }
            }
            m_state.opinionWriteIndices[identityIndex] = 0;
            m_state.stateCounters[identityIndex] = 0;
            m_state.explorationDurations[identityIndex] =
                static_cast<argos::UInt32>(m_rng->Exponential(m_state.meanExplorationTime));
            m_state.exploringStates[identityIndex] = true;
            m_state.completedPhases[identityIndex]++;
         }
      }
   }
}

void CFootBotCDM::BroadcastOpinion() {
   m_rangeAndBearingActuator->SetData(0, m_robotId);

   UInt32 disseminatingIndices[MAX_IDENTITIES];
   UInt32 disseminatingCount = 0;

   for (UInt32 i = 0; i < m_state.identityCount; ++i) {
      if (!m_state.exploringStates[i]) {
         disseminatingIndices[disseminatingCount++] = i;
      }
   }

   // Broadcast one randomly selected disseminating identity.
   if (disseminatingCount > 0) {
      UInt32 selectedOffset = m_rng->Uniform(CRange<UInt32>(0, disseminatingCount));
      UInt32 selectedIdentity = disseminatingIndices[selectedOffset];

      m_rangeAndBearingActuator->SetData(1, m_state.opinions[selectedIdentity]);
      m_rangeAndBearingActuator->SetData(2, 1);
   } else {
      m_rangeAndBearingActuator->SetData(2, 0);
   }
}

void CFootBotCDM::UpdateIdentityPopulation() {
   m_elapsedSteps++;
   m_runSteps++;

   bool allComplete = true;
   int safeIdentityCount = 25;

   for (int identityIndex = 0; identityIndex < m_state.identityCount; ++identityIndex) {
      allComplete &= (m_state.completedPhases[identityIndex] > 1);
   }

   // Reconsider the population after all identities complete both phases.
   if (allComplete && m_convergenceConfidence < 0.9) {
      if ((m_heardRobotCount > 0 || m_previousNeighborCount > 0) && (m_entropy > 0)) {
         if (m_previousNeighborCount == 0) {
            m_previousNeighborCount = m_heardRobotCount;
         }
         double neighborCount =
             (static_cast<double>(m_heardRobotCount) + m_previousNeighborCount) / 2;
         m_identityStress += (static_cast<float>(safeIdentityCount) * m_entropy -
                              static_cast<float>(neighborCount * m_state.identityCount)) /
                             (safeIdentityCount * m_entropy);
         m_previousNeighborCount = neighborCount;
      }

      // Make population changes less likely as time passes.
      float changeProbability = 1.0f / (1.0f + exp(-10.0f * (fabs(m_identityStress) - 0.5f)));
      changeProbability = changeProbability * std::exp(-(float)m_elapsedSteps / 3000.0f);

      float randomSample = m_rng->Uniform(m_state.probabilityRange);

      if (m_identityStress > 0.0f) {
         if (randomSample < changeProbability) {
            // Add an identity with a random opinion and fresh state.
            m_state.identityCount++;

            m_state.opinions[m_state.identityCount - 1] =
                (m_rng->Uniform(m_state.probabilityRange) < 0.5f);
            m_state.exploringStates[m_state.identityCount - 1] = true;
            m_state.completedPhases[m_state.identityCount - 1] = 0;
            m_state.disseminationDurations[m_state.identityCount - 1] = 0;
            m_state.stateCounters[m_state.identityCount - 1] = 0;
            m_state.explorationDurations[m_state.identityCount - 1] =
                static_cast<argos::UInt32>(m_rng->Exponential(m_state.meanExplorationTime));
            m_state.whiteObservationCounts[m_state.identityCount - 1] = 0;
            m_state.blackObservationCounts[m_state.identityCount - 1] = 0;
            m_state.opinionWriteIndices[m_state.identityCount - 1] = 0;
            for (int j = 0; j < OPINION_BUFFER_CAPACITY; ++j) {
               for (std::size_t k = 0; k < 2; ++k) {
                  m_state.receivedOpinions[m_state.identityCount - 1][j][k] = 0;
               }
            }

            m_identityStress = 0;
         }
      } else if (m_identityStress < 0.0f && m_state.identityCount > 2) {
         if (randomSample < changeProbability) {
            m_state.identityCount--;
            m_identityStress = 0;
         }
      }

      // Start a new phase and neighbour tracking period.
      for (int identityIndex = 0; identityIndex < m_state.identityCount; ++identityIndex) {
         m_state.completedPhases[identityIndex] = 0;
      }
      for (int i = 0; i < 100; ++i) {
         m_heardRobotIds[i] = 0;
      }
      m_heardRobotCount = 0;
   }
}

void CFootBotCDM::Reset() {
   m_state.Reset();

   m_rangeAndBearingActuator->ClearData();

   m_robotId = static_cast<argos::UInt8>(m_rng->Uniform(m_state.robotIdRange));

   m_state.walkDuration = (m_rng->Uniform(argos::CRange<argos::UInt32>(0, 50)));

   m_state.opinion = false;

   // Start with alternating identity opinions.
   for (int i = 0; i < MAX_IDENTITIES; ++i) {
      m_state.opinions[i] = (i % 2 == 0);
   }

   m_state.opinionSelector = (m_rng->Uniform(argos::CRange<argos::UInt32>(0, 4)));

   m_state.isRotating = true;
   m_state.walkCounter = 0;

   m_observedRobotCount = 0;
   m_observedTaskCount = 0;

   // Reset observation statistics and population adaptation.
   m_blackCount = 0;
   m_whiteCount = 0;
   m_transitionCount = 0;
   m_unchangedCount = 0;
   m_blackToBlackCount = 0;
   m_blackToWhiteCount = 0;
   m_whiteToBlackCount = 0;
   m_whiteToWhiteCount = 0;
   m_lastObservation = false;
   m_elapsedSteps = 0;
   m_convergenceConfidence = 0.5;
   m_updateTime = static_cast<argos::UInt32>(m_rng->Exponential(600));
   m_runSteps = 0;
   m_entropy = 0.0;
   m_previousEntropy = 0.0;
   m_identityStress = 0.0;
   m_identityAdded = false;
   m_previousNeighborCount = 0;

   UInt8 i;
   for (i = 0; i < OPINION_BUFFER_CAPACITY; ++i) {
      for (std::size_t j = 0; j < 2; ++j) {
         m_opinionList[i][j] = 0;
      }
   }
   m_opinionWriteIndex = 0;

   for (i = 0; i < 100; ++i) {
      m_heardRobotIds[i] = 0;
   }
   m_heardRobotCount = 0;
   m_previousHeardRobotCount = 0;

   m_state.explorationDuration =
       static_cast<argos::UInt32>(m_rng->Exponential(m_state.meanExplorationTime));
   m_state.disseminationDuration = 0;
   m_state.stateCounter = 0;
   m_state.isExploring = true;

   // Initialise each identity for a fresh exploration phase.
   for (int i = 0; i < MAX_IDENTITIES; ++i) {
      m_state.exploringStates[i] = true;
      m_state.completedPhases[i] = 0;
      m_state.disseminationDurations[i] = 0;
      m_state.stateCounters[i] = 0;
      m_state.explorationDurations[i] =
          static_cast<argos::UInt32>(m_rng->Exponential(m_state.meanExplorationTime));
      m_state.whiteObservationCounts[i] = 0;
      m_state.blackObservationCounts[i] = 0;
      m_state.opinionWriteIndices[i] = 0;
      for (int j = 0; j < OPINION_BUFFER_CAPACITY; ++j) {
         for (std::size_t k = 0; k < 2; ++k) {
            m_state.receivedOpinions[i][j][k] = 0;
         }
      }
   }
}

void CFootBotCDM::SetOpinionF() {
   m_state.opinion = true;

   // Reverse the initial alternating opinion pattern.
   for (int i = 0; i < MAX_IDENTITIES; ++i) {
      m_state.opinions[i] = (i % 2 != 0);
   }
}

void CFootBotCDM::RandomWalk() {
   // Alternate rotation with obstacle-avoiding movement.
   if (m_state.isRotating) {
      if (m_state.walkCounter < m_state.walkDuration) {
         SetWheelSpeedsFromVector(m_wheelTurning.maxSpeed * CVector2(-1, 0));
         m_state.walkCounter++;
      } else {
         m_state.isRotating = false;
         m_state.walkCounter = 0;
         m_state.walkDuration = static_cast<argos::UInt32>(m_rng->Exponential(50));
         bool collision;
         CVector2 diffusion = DiffusionVector(collision);
         SetWheelSpeedsFromVector(m_wheelTurning.maxSpeed * diffusion);
      }
   } else {
      if (m_state.walkCounter < m_state.walkDuration) {
         bool collision;
         CVector2 diffusion = DiffusionVector(collision);
         SetWheelSpeedsFromVector(m_wheelTurning.maxSpeed * diffusion);
         m_state.walkCounter++;
      } else {
         m_state.isRotating = true;
         m_state.walkCounter = 0;
         m_state.walkDuration = (m_rng->Uniform(argos::CRange<argos::UInt32>(0, 50)));
         SetWheelSpeedsFromVector(m_wheelTurning.maxSpeed * CVector2(-1, 0));
      }
   }
}

CVector2 CFootBotCDM::DiffusionVector(bool &collision) {
   const CCI_FootBotProximitySensor::TReadings &proximityReadings =
       m_proximitySensor->GetReadings();

   CVector2 diffusionVector;
   for (size_t i = 0; i < proximityReadings.size(); ++i) {
      diffusionVector += CVector2(proximityReadings[i].Value, proximityReadings[i].Angle);
   }

   // Move forward when clear; otherwise steer away from obstacles.
   if (m_diffusion.goStraightAngleRange.WithinMinBoundIncludedMaxBoundIncluded(
           diffusionVector.Angle()) &&
       diffusionVector.Length() < m_diffusion.delta) {
      collision = false;
      return CVector2::X;
   } else {
      collision = true;
      diffusionVector.Normalize();
      return -diffusionVector;
   }
}

void CFootBotCDM::SetWheelSpeedsFromVector(const CVector2 &heading) {
   CRadians headingAngle = heading.Angle().SignedNormalize();

   Real headingLength = heading.Length();

   Real baseWheelSpeed = Min<Real>(headingLength, m_wheelTurning.maxSpeed);

   // Switch turning modes using the angle thresholds.
   if (m_wheelTurning.turningMechanism == SWheelTurningParams::HARD_TURN) {
      if (Abs(headingAngle) <= m_wheelTurning.softTurnOnAngleThreshold) {
         m_wheelTurning.turningMechanism = SWheelTurningParams::SOFT_TURN;
      }
   }
   if (m_wheelTurning.turningMechanism == SWheelTurningParams::SOFT_TURN) {
      if (Abs(headingAngle) > m_wheelTurning.hardTurnOnAngleThreshold) {
         m_wheelTurning.turningMechanism = SWheelTurningParams::HARD_TURN;
      } else if (Abs(headingAngle) <= m_wheelTurning.noTurnAngleThreshold) {
         m_wheelTurning.turningMechanism = SWheelTurningParams::NO_TURN;
      }
   }
   if (m_wheelTurning.turningMechanism == SWheelTurningParams::NO_TURN) {
      if (Abs(headingAngle) > m_wheelTurning.hardTurnOnAngleThreshold) {
         m_wheelTurning.turningMechanism = SWheelTurningParams::HARD_TURN;
      } else if (Abs(headingAngle) > m_wheelTurning.noTurnAngleThreshold) {
         m_wheelTurning.turningMechanism = SWheelTurningParams::SOFT_TURN;
      }
   }

   // Calculate wheel speeds for the selected turning mode.
   Real innerWheelSpeed, outerWheelSpeed;
   switch (m_wheelTurning.turningMechanism) {
   case SWheelTurningParams::NO_TURN: {
      innerWheelSpeed = baseWheelSpeed;
      outerWheelSpeed = baseWheelSpeed;
      break;
   }
   case SWheelTurningParams::SOFT_TURN: {
      Real speedFactor = (m_wheelTurning.hardTurnOnAngleThreshold - Abs(headingAngle)) /
                         m_wheelTurning.hardTurnOnAngleThreshold;
      innerWheelSpeed = baseWheelSpeed - baseWheelSpeed * (1.0 - speedFactor);
      outerWheelSpeed = baseWheelSpeed + baseWheelSpeed * (1.0 - speedFactor);
      break;
   }
   case SWheelTurningParams::HARD_TURN: {
      innerWheelSpeed = -m_wheelTurning.maxSpeed;
      outerWheelSpeed = m_wheelTurning.maxSpeed;
      break;
   }
   }

   // Assign inner and outer speeds according to turn direction.
   Real leftWheelSpeed, rightWheelSpeed;
   if (headingAngle > CRadians::ZERO) {
      leftWheelSpeed = innerWheelSpeed;
      rightWheelSpeed = outerWheelSpeed;
   } else {
      leftWheelSpeed = outerWheelSpeed;
      rightWheelSpeed = innerWheelSpeed;
   }

   m_wheels->SetLinearVelocity(leftWheelSpeed, rightWheelSpeed);
}

REGISTER_CONTROLLER(CFootBotCDM, "footbot_cdm_controller")