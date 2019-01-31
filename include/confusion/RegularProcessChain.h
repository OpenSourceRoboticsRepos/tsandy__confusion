//
// Created by tim on 31.01.19.
//

#ifndef WACO_REGULARPROCESSCHAIN_H
#define WACO_REGULARPROCESSCHAIN_H

#include <confusion/ProcessChain.h>
#include <confusion/Parameter.h>

namespace confusion {

class RegularProcessChain : public ProcessChain {
 public:

 protected:
  template <typename T, class Params, size_t dim>
  virtual void forwardIntegrateStep(Params &params,
                        const std::shared_ptr<confusion::ProcessMeasurement> &meas,
                        const double &dt,
                        Eigen::Matrix<double,dim,dim> *covariance = nullptr) = 0;

  template<typename T, class Params, size_t dim>
  void forwardIntegrate(Params &params,
      Eigen::Matrix<double, 6, 6> *covariance = nullptr) {
    std::deque<std::shared_ptr<confusion::ProcessMeasurement>>::const_iterator measIter = measurements_.begin();
//    std::cout << "# measurements=" << measurements_.size() << "; tStart=" << tStart() << "; tEnd=" << tEnd() << "; first_t=" << (*measIter)->t() << "; second_t=" << (*(measIter + 1))->t() << std::endl;

    //Move to the measurement at or before tStart()
    while ((measIter + 1) != measurements_.end() && (*(measIter + 1))->t() <= tStart())
      ++measIter;

    //Propagate from tStart() to t_meas_1
    if ((measIter + 1) != measurements_.end() && (*measIter)->t() <= tStart()) {
      forwardIntegrateStep(params, *measIter, (*(measIter + 1))->t() - tStart(), covariance);
      ++measIter;
    } else {
      //This when there is no imu measurement preceeding t_
      forwardIntegrateStep(params, *measIter, (*measIter)->t() - tStart(), covariance);
    }

    //Iterate through the imu measurements
    while ((measIter + 1) != measurements_.end() && (*(measIter + 1))->t() <= tEnd()) {
      forwardIntegrateStep(params, *measIter, (*(measIter + 1))->t() - (*measIter)->t(), covariance);
      ++measIter;
    }

    //Propogate the last chunk of time. Don't do anything else if the last IMU measurement is directly at tEnd()
    if ((*measIter)->t() < tEnd()) {
      forwardIntegrateStep(params, *measIter, tEnd() - (*measIter)->t(), covariance);
    }
  }

  std::vector<ParameterInfo> &stateParameterInfo_; ///< Holds the relevant Parameter attributes needed for cost computation. Shoudl be set in createCostFuction.
  std::vector<ParameterInfo> &staticParameterInfo_; ///< Holds the relevant Parameter attributes needed for cost computation. Shoudl be set in createCostFuction.
};

} // namespace confusion


#endif //WACO_REGULARPROCESSCHAIN_H
