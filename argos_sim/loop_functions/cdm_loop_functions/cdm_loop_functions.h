#ifndef CDM_LOOP_FUNCTIONS_H
#define CDM_LOOP_FUNCTIONS_H

#include <fstream>
#include <string>
#include <vector>
#include <argos3/core/utility/math/vector2.h>
#include <argos3/core/simulator/loop_functions.h>
#include <argos3/core/simulator/entity/floor_entity.h>
#include <argos3/core/utility/math/range.h>
#include <argos3/core/utility/math/rng.h>

using namespace argos;

class CCDMLoopFunctions : public CLoopFunctions {
 public:
   CCDMLoopFunctions();
   virtual ~CCDMLoopFunctions() {}

   virtual void Init(TConfigurationNode &node);
   virtual void Reset();
   virtual void Destroy();
   virtual CColor GetFloorColor(const CVector2 &position);
   virtual void PreStep();

 private:
   Real m_tileHalfSide;
   Real m_arenaSize;
   UInt32 m_runTime;

   std::vector<CVector2> m_blackTilePositions;

   std::vector<CVector2> m_allTilePositions;

   UInt32 m_blackTileCount;

   CFloorEntity *m_floor;
   CRandom::CRNG *m_rng;

   std::string m_opinionOutputPath;
   std::ofstream m_opinionOutput;

   std::string m_identityOutputPath;
   std::ofstream m_identityOutput;
   std::string m_finalOutputPath;
   std::ofstream m_finalOutput;

   UInt32 m_collectedFood;
   SInt64 m_energy;

   UInt32 m_energyPerWalkingRobot;
};

#endif
