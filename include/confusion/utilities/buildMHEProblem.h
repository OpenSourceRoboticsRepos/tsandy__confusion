//
// Created by tim on 03.03.19.
//

#ifndef CONFUSION_BUILDMHEPROBLEM_H
#define CONFUSION_BUILDMHEPROBLEM_H

#include <ceres/ceres.h>
#include "confusion/StateVector.h"
#include "confusion/StaticParameterVector.h"
#include "confusion/PriorConstraint.h"

namespace confusion {

void buildMHEProblem(ceres::Problem* &problem, const ceres::Problem::Options &problemOptions,
                     StateVector &stateVector, StaticParameterVector &staticParameters,
                     PriorConstraint &priorConstraint) {
  //Remove the old problem and set up the new one
  //todo Use the same problem all of the time? How much can be retained?
std::cout << "here0 " << (bool)problem << std::endl;
  if(problem)
    delete problem;
  problem = new ceres::Problem(problemOptions);
std::cout << "here1 " << (bool)problem << std::endl;
  //Start with all static parameters deactivated and activate them as they appear linked to measurements
  stateVector.deactivateParameters();
  staticParameters.deactivateParameters();

  for(int i=0; i<stateVector.size(); ++i) {
    int numUpdateCosts = 0;
    int numProcessCosts = 0;

    //Add update residual blocks
    for (int j=0; j<stateVector[i]->numUpdateSensors(); ++j) {
      for (int k=0; k<stateVector[i]->updateMeasurements_[j].size(); ++k) {
#ifdef OPT_DEBUG
        std::cout << "State at " << stateVector[i]->t_ << ". Adding update cost type " << j << " at index " << k << std::endl;
#endif
        //todo Check nullptr even though it should never be null?
        if (stateVector[i]->updateMeasurements_[j][k]->addCostToProblem(problem,
                                                                         stateVector[i]->parameters_, staticParameters)) {
          ++numUpdateCosts;
        }
      }
    }

    //Add process update residual blocks
    if (i < stateVector.size()-1) { //The most recent state does not have any process measurements active
      for (int j=0; j<stateVector[i]->numProcessSensors(); ++j) {
        if (stateVector[i]->processChains_[j]->ready()) {
#ifdef OPT_DEBUG
          std::cout << "State at " << stateVector[i]->t_ << ". Adding process cost type " << j << std::endl;
#endif
          if (stateVector[i]->processChains_[j]->addCostToProblem(problem,
                                                                   stateVector[i]->parameters_, stateVector[i+1]->parameters_,
                                                                   staticParameters)) {
            ++numProcessCosts;
          }
        }
      }
    }

#ifdef OPT_DEBUG
    std::cout << "Added " << numUpdateCosts << " update costs and " <<
				numProcessCosts << " process costs for the state at " << stateVector[i]->t_ << std::endl;
#endif
  }

  //Initialize the prior constraint if this is the first problem
  if (!priorConstraint.initialized()) {
    //Set up the prior constraint for the first problem
    for (int i=0; i<stateVector.front()->parameters_.size(); ++i) {
      if (stateVector.front()->parameters_[i].isActive() &&
          stateVector.front()->parameters_[i].immediatelyAddToPrior() &&
          !stateVector.front()->parameters_[i].priorConstraintActive()) {
//std::cout << "initializing state parameter prior constraint. i=" << i << std::endl;
        priorConstraint.addStateParameterAndActivate(stateVector.front()->parameters_[i]);
      }
//			else {
//std::cout << "no prior constraint active for state parameter" << std::endl;
//			}
    }

    priorConstraint.fixMarginalizedParams();
    priorConstraint.initialize();
  }

  //Check if there are static parameters that need to be immediately added to the prior constraint
  for (auto& iter: staticParameters) {
    if (iter.second.isActive() &&
        iter.second.immediatelyAddToPrior() &&
        !iter.second.priorConstraintActive() &&
        !iter.second.isConstant()) {
      //Add the parameter to the prior constraint the first time it goes active
      //todo Make this a separate function in the prior constraint?
      priorConstraint.addStaticParameter(iter.second);
#ifdef OPT_DEBUG
      std::cout << "Added static parameter with size " << iter.second.size() <<
					" to the problem and immediately activated it." << std::endl;
#endif
    }
  }

  //Create and add the prior cost
  //todo Not handling deletion of the prior cost!
  PriorCost* priorCostPtr = priorConstraint.createPriorCost();
  problem->AddResidualBlock(priorCostPtr, NULL, priorConstraint.priorParams_);

  //Add the active state parameters to the problem
  for(int i=0; i<stateVector.size(); ++i) {
    int numParameters = 0;
    for (int j=0; j<stateVector[i]->parameters_.size(); ++j) {
      if (stateVector[i]->parameters_[j].isActive()) {
//std::cout << "Adding state parameter. i=" << i << "; j=" << j << std::endl;
        stateVector[i]->parameters_[j].addToProblem(problem);
        ++numParameters;
      }
    }
#ifdef OPT_DEBUG
    std::cout << "Added " << numParameters << " of " << stateVector[i]->parameters_.size() <<
				" parameters for the state at " << stateVector[i]->t_ << std::endl;
#endif
  }

  //Add the active static parameters to the problem
  for (auto& iter: staticParameters) {
//	for (int i=0; i<staticParameters.numParameters(); ++i) {
    if (iter.second.isActive()) {
      iter.second.addToProblem(problem);

#ifdef OPT_DEBUG
      std::cout << "Added static parameter with size " <<
					iter.second.size() << " to the problem. priorConstraintActive=" <<
					iter.second.priorConstraintActive() << std::endl;
#endif
    }
  }
}

/**
 * Build the prior portion of the MHE problem
 * @param numStatesToMarginalize
 * @param problem
 * @param problemOptions
 * @param stateVector
 * @param staticParameters
 * @param priorConstraint
 * @param priorParameterBlocks The parameter data pointers for parameters in the prior problem
 * @return The local size of the parameters to be marginalized
 */
int buildPriorProblem(size_t numStatesToMarginalize,
                      ceres::Problem* &problem, const ceres::Problem::Options &problemOptions,
                      StateVector &stateVector, StaticParameterVector &staticParameters,
                      PriorConstraint &priorConstraint,
                      std::vector<double*> &priorParameterBlocks) {
  //Remove the old problem and set up the new one
  if(problem)
    delete problem;
  problem = new ceres::Problem(problemOptions);

  if (numStatesToMarginalize >= stateVector.size()) {
    std::cout << "ERROR: ConFusor::buildPriorProblem requested for too many states!" << std::endl;
    numStatesToMarginalize = stateVector.size() - 1;
  }

  //For maginalization, we build the prior problem from scratch, but keep the prior constraint from the previous marginalization.

#ifdef OPT_DEBUG
  std::cout << "---Building the prior problem to marginalize " << numStatesToMarginalize << " states---" << std::endl;
#endif

  //Start with all static parameters deactivated and activate them as they appear linked to measurements
  stateVector.deactivateParameters();
  staticParameters.deactivateParameters();

  //Add the prior constraint from the previous problem first, since we will rebuild the prior constraint here as well
  if (!priorConstraint.initialized()) {
    std::cout << "ERROR: Marginalization cannot be performed before the PriorConstraint has been initialized!" << std::endl;
    abort();
  }
  PriorCost* priorCostPtr = priorConstraint.createPriorCost();
  problem->AddResidualBlock(priorCostPtr, NULL, priorConstraint.priorParams_);

  //Add costs connected to the states to be marginalized
  for(int i=0; i<numStatesToMarginalize; ++i) {
    int numUpdateCosts = 0;
    int numProcessCosts = 0;

    //Add update residual blocks
    for (int j=0; j<stateVector[i]->numUpdateSensors(); ++j) {
      for (int k=0; k<stateVector[i]->updateMeasurements_[j].size(); ++k) {
#ifdef OPT_DEBUG
        std::cout << "State at " << stateVector[i]->t_ << ". Adding update cost type " << j << " at index " << k << std::endl;
#endif
        //todo Check nullptr even though it should never be null?
        ceres::ResidualBlockId residualBlockId;
        if (stateVector[i]->updateMeasurements_[j][k]->addCostToProblem(problem,
                                                                         stateVector[i]->parameters_, staticParameters)) {
          ++numUpdateCosts;
        }
      }
    }

    //Add process update residual blocks
    for (int j=0; j<stateVector[i]->numProcessSensors(); ++j) {
      if (stateVector[i]->processChains_[j]->ready()) {
#ifdef OPT_DEBUG
        std::cout << "State at " << stateVector[i]->t_ << ". Adding process cost type " << j << std::endl;
#endif
        if (stateVector[i]->processChains_[j]->addCostToProblem(problem,
                                                                 stateVector[i]->parameters_, stateVector[i+1]->parameters_,
                                                                 staticParameters)) {
          ++numProcessCosts;
        }
      }
    }

#ifdef OPT_DEBUG
    std::cout << "Added " << numUpdateCosts << " update costs and " <<
				numProcessCosts << " process costs for the state at " << stateVector[i]->t_ << std::endl;
#endif
  }

  // Add the state parameters for the states to be marginalized, plus the next state
  // Keep track of the parameter sizes
  // Add the active parameters of the new leading state to the next priorConstraint
  //We also need to explicitly specify the parameter ordering to make sure it is correct for marginalizing the first states only.
  //Ordering for e.g. marginalizing two states is: [x0, x1, x2, s_marg, s_new]
  int margParamLocalSize = 0;
  int stayParamLocalSize = 0;
  priorConstraint.clearStateParameters();
  priorParameterBlocks.clear();
  for(int i=0; i<=numStatesToMarginalize; ++i) {
    int numParameters = 0;
    for (int j=0; j<stateVector[i]->parameters_.size(); ++j) {
      if (stateVector[i]->parameters_[j].isActive() &&
          !stateVector[i]->parameters_[j].isConstant()) {
//std::cout << "Adding state parameter. i=" << i << "; j=" << j << std::endl;
        stateVector[i]->parameters_[j].addToProblem(problem);

        if (i < numStatesToMarginalize)
          margParamLocalSize += stateVector[i]->parameters_[j].localSize();
        else {
          stayParamLocalSize += stateVector[i]->parameters_[j].localSize();
          priorConstraint.addStateParameter(stateVector[i]->parameters_[j]);
        }

        if (!stateVector[i]->parameters_[j].isConstant()) {
          priorParameterBlocks.push_back(stateVector[i]->parameters_[j].data_);
        }
        ++numParameters;
      }
    }
#ifdef OPT_DEBUG
    std::cout << "Added " << numParameters << " of " << stateVector[i]->parameters_.size() <<
				" parameters for the state at " << stateVector[i]->t_ << std::endl;
#endif
  }

  //Add any new active static parameters to the prior constraint
  for (auto& iter: staticParameters) {
    if (iter.second.isActive()) {
      iter.second.addToProblem(problem);
      bool addToPriorConstraint = false;
      if (!iter.second.isConstant() && !iter.second.priorConstraintActive()) {
        priorConstraint.addStaticParameter(iter.second);
        addToPriorConstraint = true;
      }
#ifdef OPT_DEBUG
      std::cout << "Added static parameter with size " <<
                iter.second.size() << ". addToPriorConstraint=" << addToPriorConstraint << std::endl;
#endif
    }
  }

  //Add all static parameters in the prior problem at the end of the parameter vector
  for (const auto& p: priorConstraint.staticPriorParameters_)
    priorParameterBlocks.push_back(p->data_);

  return margParamLocalSize;
}

} // namespace confusion
#endif //CONFUSION_BUILDMHEPROBLEM_H
