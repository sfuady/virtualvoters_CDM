#include "cdm_loop_functions.h"
#include <argos3/core/simulator/simulator.h>
#include <argos3/core/utility/configuration/argos_configuration.h>
#include <argos3/plugins/robots/foot-bot/simulator/footbot_entity.h>
#include <controllers/footbot_cdm/footbot_cdm.h>

CCDMLoopFunctions::CCDMLoopFunctions()
    : m_floor(NULL), m_rng(NULL), m_collectedFood(0), m_energy(0), m_energyPerWalkingRobot(1) {}

void CCDMLoopFunctions::Init(TConfigurationNode &node) {
   try {
      // Read the simulation settings.
      TConfigurationNode &cdmNode = GetNode(node, "CDM");

      m_floor = &GetSpace().GetFloorEntity();

      UInt32 blackTileCount;
      GetNodeAttribute(cdmNode, "items", blackTileCount);

      GetNodeAttribute(cdmNode, "radius", m_tileHalfSide);
      GetNodeAttribute(cdmNode, "arenasize", m_arenaSize);
      GetNodeAttribute(cdmNode, "runtime", m_runTime);

      m_rng = CRandom::CreateRNG("argos");

      // Generate the tile centres across the arena.
      float start = -1 * (m_arenaSize / 2) + m_tileHalfSide;
      float end = (m_arenaSize / 2) + m_tileHalfSide;
      float step = m_tileHalfSide * 2;

      for (float x = start; x < end; x += step) {
         for (float y = start; y < end; y += step) {
            m_allTilePositions.push_back(CVector2(x, y));
         }
      }

      // Randomly choose which tiles are black.
      m_rng->Shuffle(m_allTilePositions);

      for (UInt32 i = 0; i < blackTileCount; ++i) {
         m_blackTilePositions.push_back(m_allTilePositions[i]);
      }

      printf("Black ratio: %zu/%zu\n", m_blackTilePositions.size(), m_allTilePositions.size());

      m_blackTileCount = blackTileCount;

      // Append results to the output files.
      GetNodeAttribute(cdmNode, "output", m_opinionOutputPath);

      m_opinionOutput.open(m_opinionOutputPath.c_str(), std::ios_base::app | std::ios_base::out);

      GetNodeAttribute(cdmNode, "output2", m_identityOutputPath);
      m_identityOutput.open(m_identityOutputPath.c_str(), std::ios_base::app | std::ios_base::out);

      GetNodeAttribute(cdmNode, "output3", m_finalOutputPath);
      m_finalOutput.open(m_finalOutputPath.c_str(), std::ios_base::app | std::ios_base::out);

   } catch (CARGoSException &ex) {
      THROW_ARGOSEXCEPTION_NESTED("Error parsing loop functions!", ex);
   }
}

void CCDMLoopFunctions::Reset() {
   m_collectedFood = 0;
   m_energy = 0;

   m_opinionOutput.close();

   m_opinionOutput.open(m_opinionOutputPath.c_str(), std::ios_base::app | std::ios_base::out);

   // Choose a new black-tile layout.
   m_blackTilePositions.clear();

   m_rng->Shuffle(m_allTilePositions);

   for (UInt32 i = 0; i < m_blackTileCount; ++i) {
      m_blackTilePositions.push_back(m_allTilePositions[i]);
   }
}

void CCDMLoopFunctions::Destroy() { m_opinionOutput.close(); }

CColor CCDMLoopFunctions::GetFloorColor(const CVector2 &position) {
   for (UInt32 i = 0; i < m_blackTilePositions.size(); ++i) {
      float tileHalfSide = m_tileHalfSide;

      CVector2 diff = position - m_blackTilePositions[i];

      // Check whether the position lies inside this black tile.
      if (fabs(diff.GetX()) <= tileHalfSide && fabs(diff.GetY()) <= tileHalfSide) {
         return CColor::BLACK;
      }
   }

   return CColor::WHITE;
}

void CCDMLoopFunctions::PreStep() {
   UInt32 walkingRobotCount = 0;

   UInt32 whiteOpIdentityCount = 0;
   UInt32 predictorIdentityCount = 0;
   UInt32 whiteOpPercentage = 0;
   UInt32 robotIndex = 0;

   CSpace::TMapPerType &footbots = GetSpace().GetEntitiesByType("foot-bot");

   bool first = true;
   for (CSpace::TMapPerType::iterator it = footbots.begin(); it != footbots.end(); ++it) {
      CFootBotEntity &footbot = *any_cast<CFootBotEntity *>(it->second);
      CFootBotCDM &controller =
          dynamic_cast<CFootBotCDM &>(footbot.GetControllableEntity().GetController());

      
      // Count identities and those holding a white opinion.
      UInt32 identityCount = controller.GetTotalID();
      for (int i = 0; i < identityCount; ++i) {
         ++predictorIdentityCount;
         if (controller.IsWhiteOpM(i)) {
            ++whiteOpIdentityCount;
         }
      }
   

      // Set the opinion for alternating robots on the first tick.
      if (GetSpace().GetSimulationClock() == 1) {
         if (robotIndex % 2 == 0) {
            controller.SetOpinionF();
         }
         robotIndex++;
      }

      // Call these getters once per step, using the first robot.
      if (first) {
         controller.GetBlackRatio();
         controller.GetTransRatio();
         controller.GetNRobot();
         first = false;
      }
   }

   m_energy -= walkingRobotCount * m_energyPerWalkingRobot;

   // Calculate the percentage of identities with a white opinion.
   if (predictorIdentityCount != 0) {
      whiteOpPercentage = (static_cast<UInt32>(static_cast<Real>(100) * whiteOpIdentityCount /
                                                (predictorIdentityCount)));
   } else {
      whiteOpPercentage = 0;
   }

   UInt32 t = GetSpace().GetSimulationClock();

   // Record results every 10 ticks.
   if (t % 10 == 0) {
      if (t > 0) {
         m_opinionOutput << ",";
         m_identityOutput << ",";
      }

      m_opinionOutput << whiteOpPercentage;
      m_identityOutput << predictorIdentityCount;
   }

   // Finish the output rows at the configured runtime.
   if (t == m_runTime) {
      m_opinionOutput << '\n';
      m_identityOutput << '\n';
   }

   if (GetSpace().GetSimulationClock() == m_runTime) {
      m_finalOutput << whiteOpPercentage << '\n';
   }
}

REGISTER_LOOP_FUNCTIONS(CCDMLoopFunctions, "cdm_loop_functions")