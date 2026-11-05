#ifndef FOOTBOT_CDM_H
#define FOOTBOT_CDM_H

#include <argos3/core/control_interface/ci_controller.h>
#include <argos3/plugins/robots/generic/control_interface/ci_differential_steering_actuator.h>
#include <argos3/plugins/robots/generic/control_interface/ci_leds_actuator.h>
#include <argos3/plugins/robots/generic/control_interface/ci_range_and_bearing_actuator.h>
#include <argos3/plugins/robots/generic/control_interface/ci_range_and_bearing_sensor.h>
#include <argos3/plugins/robots/foot-bot/control_interface/ci_footbot_proximity_sensor.h>
#include <argos3/plugins/robots/foot-bot/control_interface/ci_footbot_light_sensor.h>
#include <argos3/plugins/robots/foot-bot/control_interface/ci_footbot_motor_ground_sensor.h>
#include <argos3/core/utility/math/rng.h>
#include <cstddef>
#include <cstdint>

using namespace argos;

class CFootBotCDM : public CCI_Controller {
   static constexpr std::size_t MAX_IDENTITIES = 200;
   static constexpr std::size_t OPINION_BUFFER_CAPACITY = 10;

 public:
   struct SDiffusionParams {
      Real delta;

      CRange<CRadians> goStraightAngleRange;

      SDiffusionParams();

      void Init(TConfigurationNode &node);
   };

   struct SWheelTurningParams {
      enum ETurningMechanism { NO_TURN = 0, SOFT_TURN, HARD_TURN } turningMechanism;

      CRadians hardTurnOnAngleThreshold;
      CRadians softTurnOnAngleThreshold;
      CRadians noTurnAngleThreshold;

      Real maxSpeed;

      void Init(TConfigurationNode &node);
   };

   struct SStateData {

      CRange<Real> probabilityRange;

      CRange<UInt32> robotIdRange;

      size_t walkCounter;

      size_t walkDuration;

      size_t explorationDuration;
      size_t disseminationDuration;
      size_t stateCounter;
      bool isExploring;

      size_t identityCount;
      size_t meanExplorationTime;
      size_t meanDisseminationTime;
      Real sensorNoise;

      Real communicationNoise;

      bool opinion;

      // One independent exploration/dissemination state per virtual identity.
      bool opinions[MAX_IDENTITIES];
      size_t opinionSelector;

      size_t explorationDurations[MAX_IDENTITIES];
      size_t disseminationDurations[MAX_IDENTITIES];
      size_t stateCounters[MAX_IDENTITIES];
      bool exploringStates[MAX_IDENTITIES];
      size_t completedPhases[MAX_IDENTITIES];

      size_t blackObservationCounts[MAX_IDENTITIES];
      size_t whiteObservationCounts[MAX_IDENTITIES];

      uint8_t receivedOpinions[MAX_IDENTITIES][OPINION_BUFFER_CAPACITY][2];
      uint8_t opinionWriteIndices[MAX_IDENTITIES];

      bool isRotating;

      SStateData();
      void Init(TConfigurationNode &node);
      void Reset();
   };

   CFootBotCDM();

   virtual ~CFootBotCDM() {}

   virtual void Init(TConfigurationNode &node);

   virtual void ControlStep();

   virtual void Reset();

   virtual void Destroy() {}

   inline bool IsWhiteOp() const { return m_state.opinion; }

   inline bool IsWhiteOpM(int i) const { return m_state.opinions[i]; }

   inline uint32_t obsrobot() const { return m_observedRobotCount; }

   inline uint32_t obstask() const { return m_observedTaskCount; }

   inline uint32_t getHopCount() const { return m_hopCount; }

   inline uint32_t GetTotalID() const { return m_state.identityCount; }

   uint8_t m_heardRobotCount, m_previousHeardRobotCount;
   inline uint32_t GetNRobot() const { return m_heardRobotCount; }

   virtual void SetOpinionF();

   uint32_t m_blackCount, m_whiteCount, m_transitionCount, m_unchangedCount, m_blackToBlackCount,
       m_blackToWhiteCount, m_whiteToBlackCount, m_whiteToWhiteCount;
   double m_entropy, m_previousEntropy;
   bool m_lastObservation;
   size_t m_observationIdCount;

   uint32_t m_elapsedSteps;
   uint32_t m_updateTime;
   uint32_t m_runSteps;
   double m_convergenceConfidence;
   double m_identityStress;
   double m_previousNeighborCount;
   bool m_identityAdded;

   inline int GetBlackRatio() const {
      uint16_t total = m_blackCount + m_whiteCount;
      if (total == 0) {
         return 0;
      }
      return static_cast<int>((static_cast<double>(m_blackCount) / total) * 100.0);
   }

   inline int GetTransRatio() const {
      uint16_t total = m_transitionCount + m_unchangedCount;
      if (total == 0) {
         return 0;
      }
      return static_cast<int>((static_cast<double>(m_transitionCount) / total) * 100.0);
   }

   inline int GetNumObs() const { return m_observationIdCount; }

 private:
   void UpdateOpinionLeds();
   bool ReadGroundObservation();
   void RecordObservation(bool isBlack);
   void UpdateObservationEntropy();
   void ReceiveOpinions();
   void UpdateIdentityStates();
   void BroadcastOpinion();
   void UpdateIdentityPopulation();
   void RandomWalk();

   CVector2 DiffusionVector(bool &collision);

   void SetWheelSpeedsFromVector(const CVector2 &heading);

   // Hardware interfaces and random-number generator.
   CCI_DifferentialSteeringActuator *m_wheels;

   CCI_LEDsActuator *m_leds;

   CCI_RangeAndBearingActuator *m_rangeAndBearingActuator;

   CCI_RangeAndBearingSensor *m_rangeAndBearingSensor;

   CCI_FootBotProximitySensor *m_proximitySensor;

   CCI_FootBotLightSensor *m_lightSensor;

   CCI_FootBotMotorGroundSensor *m_groundSensor;

   CRandom::CRNG *m_rng;

   uint8_t m_robotId;

   uint32_t m_observedRobotCount, m_observedTaskCount;

   uint8_t m_opinionList[OPINION_BUFFER_CAPACITY][2];
   uint8_t m_opinionWriteIndex;

   uint8_t m_heardRobotIds[100];

   uint8_t m_hopCount;

   bool m_isLeader;
   bool m_isPredictor;

   SStateData m_state;

   SWheelTurningParams m_wheelTurning;

   SDiffusionParams m_diffusion;
};

#endif