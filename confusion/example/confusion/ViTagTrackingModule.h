//
// Created by tim on 19.01.20.
//

#ifndef CONFUSION_VITAGTRACKINGMODULE_H
#define CONFUSION_VITAGTRACKINGMODULE_H

#include "confusion/SensorEnumDefinition.h"
#include "confusion/ImuState.h"
#include "confusion/TagTracker.h"

namespace confusion {

class ViTagTrackingModule : TagTracker<ImuState> {

};

} // namespace confusion

#endif //CONFUSION_VITAGTRACKINGMODULE_H
