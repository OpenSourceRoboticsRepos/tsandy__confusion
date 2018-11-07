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

#ifndef VI_EXTERNALREFERENCEFRAME_H
#define VI_EXTERNALREFERENCEFRAME_H

#include <vector>
#include "confusion/utilities/Pose.h"

namespace confusion {

struct ExternalReferenceFrame {
  ExternalReferenceFrame(const Pose<double> &pose, const std::string &frameName): //, const bool initialized = false):
      T_w_ref_(pose), frameName_(frameName) { }

  Pose<double> T_w_ref_; //<Offset from external reference frame to estimator world frame
  std::string frameName_;
//  bool initialized_ = false; Only add these once they are initialized. No need to have an initialized flag.
};

} // namespace confusion

//class ExternalReferenceFrames {
// public:
//
//  const bool empty() const { return frameVector_.empty(); }
//
//  std::vector<ExternalReferenceFrame> frameVector_;
//  std::map<std::string, int> frameNameMap_;  //<tagId,tagVector index>
//};


#endif //VI_EXTERNALREFERENCEFRAME_H
