/*
 * Copyright 2018 Timothy Sandy
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef INCLUDE_CONFUSION_LOGGER_H_
#define INCLUDE_CONFUSION_LOGGER_H_

#include <fstream>
#include "confusion/Parameter.h"
#include "confusion/State.h"

namespace confusion {

/**
 * @brief Logger produces a human-readable text log file.
 *
 * If a state is passed to the constructor, there is a header of the form
 * 		State names
 * 		num name
 *		num name
 * 		...
 * where
 *		num is the number of dimensions of this parameter
 *		name is the name of this parameter, state batches are imported into variables of this name if using the provided Matlab script
 *
 * The body of the log file is always in the form
 * 		Start log
 *		ID n1 n2 n3 n4 ... nN
 * 		ID n1 n2 n3 n4 ... nN
 *		...
 * where ID identifies the recorded data
 *      BP: Batch of Process residuals
 *      BS: Batch of States
 *      BU: Batch of Update residuals
 *      PI: PrIor residuals
 *      PO: PrOcess residuals
 *      SP: Static Parameters
 *      ST: STate
 *      UR: Update Residuals
 *      UU: User data vector
 *
 * Batches of x with n entries start with
 *      Bx n
 * continue with the corresponding lines, and end with
 *      Bx -1
 *  e. g. for a state bath the entry would be
 *      BS 3
 *      ST ...
 *      ST...
 *      ST...
 *      BS -1
 *
 * The resulting log file can be imported by /matlab/importConFusionFromText.m
 */
class Logger {
 public:
  Logger(const std::string fName) : file_(fName) {
    file_.precision(9);
    startLog();
  }

  Logger(const std::string fName, const State &firstState) : file_(fName) {
    file_.precision(9);
    writeHeader(firstState);
    startLog();
  }

  ~Logger() {
    file_.close();
  }

  void writeBatch(StateVector stateVector) {
    file_ << "BS " << stateVector.size() << "\n";
    for (const auto &state : stateVector) {
      file_ << "ST " << state->t_ << " ";
      for (const auto &parameter : state->parameters_) {
        for (int k = 0; k < parameter.size(); ++k) {
          file_ << parameter.data_[k] << " ";
        }
      }
      file_ << "\n";
    }
    file_ << "BS -1\n";
  }

  void writeStaticParameters(StaticParameterVector staticParameterVector, double t) {
    file_ << "SP " << staticParameterVector.size() << "\n";
    for (const auto &parameter : staticParameterVector) {
      file_ << parameter.second.name() << " " << t << " ";
      for (int k = 0; k < parameter.second.size(); ++k) {
        file_ << parameter.second.data_[k] << " ";
      }
      file_ << "\n";
    }
    file_ << "SP -1\n";
  }

  void writeResiduals(const Eigen::VectorXd &priorResidual,
                      const std::vector<Eigen::VectorXd> &processResiduals,
                      const std::vector<Eigen::VectorXd> &updateResiduals) {
    writePriorResiduals(priorResidual);
    writeProcessResiduals(processResiduals);
    writeUpdateResiduals(updateResiduals);
  }

  void writePriorResiduals(const Eigen::VectorXd &priorResidual) {
    file_ << "PI " << priorResidual.transpose() << "\n";
  }

  void writeProcessResiduals(const std::vector<Eigen::VectorXd> &processResiduals) {
    file_ << "BP " << processResiduals.size() << "\n";
    for (const auto &processResidual : processResiduals) {
      file_ << "PO " << processResidual.transpose() << "\n";
    }
    file_ << "BP -1\n";
  }

  void writeUpdateResiduals(const std::vector<Eigen::VectorXd> &updateResiduals) {
    file_ << "BU " << updateResiduals.size() << "\n";
    for (const auto &updateResidual : updateResiduals) {
      file_ << "UR " << updateResidual.transpose() << "\n";
    }
    file_ << "BU -1\n";
  }

  void writeUserDataVector(const Eigen::VectorXd &userData) {
    file_ << "UU ";
    for (int k = 0; k < userData.rows(); ++k) {
      file_ << userData(k) << " ";
    }
    file_ << "\n";
  }

 private:
  void startLog() {
    file_ << "Start log\n";
  }

  void writeHeader(const State &state) {
    // Write first line which defines structure of state
    file_ << "State names\n";
    for (const Parameter &parameter : state.parameters_) {
      file_ << parameter.size() << " " << parameter.name() << "\n";
    }
  }

  std::ofstream file_;
  int batchSeq = 0;
};

} // namespace confusion

#endif /* INCLUDE_CONFUSION_LOGGER_H_ */
