/*
 * Copyright (c) 2026 - Eric Parsonage
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * * Redistributions of source code must retain the above copyright
 *   notice, this list of conditions and the following disclaimer.
 * * Redistributions in binary form must reproduce the above copyright
 *   notice, this list of conditions and the following disclaimer in
 *   the documentation and/or other materials provided with the
 *   distribution.
 * * Neither the name of the copyright holder nor the names of its
 *   contributors may be used to endorse or promote products derived
 *   from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

/*
 * An example propagation model plugin: log-distance path loss.
 *
 * Selected with the PHY parameter propagationmodel=logdistance, which loads
 * libpropagationmodellogdistance.so. Up to the reference distance d0 the
 * path loss is free space; beyond it the loss grows by 10 n log10(d / d0):
 *
 *   L(d) = FSPL(d, f)                          d <= d0
 *   L(d) = FSPL(d0, f) + 10 n log10(d / d0)    d >  d0
 *
 * With the default exponent n = 2 this is the built-in freespace model.
 *
 * The plugin shows the three entry points a propagation model plugin may
 * export, declared in propagationmodelalgorithm.h:
 * registerPropagationModelConfiguration registers its parameters,
 * registerPropagationModelStatistics its statistics, and
 * createPropagationModel makes the algorithm for one NEM from the PHY's
 * configuration. Every NEM registers the parameters and statistics of every
 * plugin found, so each name begins propagationmodel.logdistance.
 */

#include "propagationmodelalgorithm.h"
#include "locationinfo.h"

#include "emane/configurationregistrar.h"
#include "emane/configurationupdate.h"
#include "emane/statisticregistrar.h"

#include <cmath>
#include <limits>
#include <map>

namespace
{
  const std::string EXPONENT{"propagationmodel.logdistance.exponent"};

  const std::string REFERENCE_DISTANCE{"propagationmodel.logdistance.referencedistance"};

  // each NEM's count of path loss calculations
  std::map<EMANE::NEMId, EMANE::StatisticNumeric<std::uint64_t> *> calculations;

  // free space path loss in dB at frequency dFrequencyHz and distance dDistanceMeters
  double freeSpacePathloss(double dFrequencyHz, double dDistanceMeters)
  {
    const double FSPL_CONST{41.916900439033640};

    return 20.0 * log10(FSPL_CONST * (dFrequencyHz / 1000000.0) * (dDistanceMeters / 1000.0));
  }

  class LogDistancePropagationModelAlgorithm : public EMANE::PropagationModelAlgorithm
  {
  public:
    LogDistancePropagationModelAlgorithm(double dExponent,
                                         double dReferenceDistanceMeters,
                                         EMANE::StatisticNumeric<std::uint64_t> * pCalculations):
      dExponent_{dExponent},
      dReferenceDistanceMeters_{dReferenceDistanceMeters},
      pCalculations_{pCalculations}{}

    std::pair<std::vector<double>, bool>
    operator()(EMANE::NEMId,
               const EMANE::LocationInfo & locationInfo,
               const EMANE::FrequencySegments & segments) override
    {
      // at least one location is unknown
      if(!locationInfo.isValid())
        {
          return {{},false};
        }

      std::vector<double> pathloss(segments.size(),0);

      double dDistance{locationInfo.getDistanceMeters()};

      if(dDistance)
        {
          size_t i{};

          for(const auto & segment : segments)
            {
              double dFrequencyHz = segment.getFrequencyHz();

              double val =
                dDistance <= dReferenceDistanceMeters_ ?
                freeSpacePathloss(dFrequencyHz, dDistance) :
                freeSpacePathloss(dFrequencyHz, dReferenceDistanceMeters_) +
                10.0 * dExponent_ * log10(dDistance / dReferenceDistanceMeters_);

              pathloss[i++] = val < 0 ? 0 : val;
            }
        }

      if(pCalculations_)
        {
          ++*pCalculations_;
        }

      return {pathloss,true};
    }

  private:
    const double dExponent_;
    const double dReferenceDistanceMeters_;
    EMANE::StatisticNumeric<std::uint64_t> * pCalculations_;
  };
}

extern "C"
{
  void registerPropagationModelConfiguration(EMANE::NEMId,
                                             EMANE::ConfigurationRegistrar & registrar)
  {
    registrar.registerNumeric<double>(EXPONENT,
                                      EMANE::ConfigurationProperties::DEFAULT,
                                      {2.0},
                                      "Log-distance path loss exponent: the path loss grows by"
                                      " 10 times this many dB per decade of distance beyond the"
                                      " reference distance.",
                                      0.0);

    registrar.registerNumeric<double>(REFERENCE_DISTANCE,
                                      EMANE::ConfigurationProperties::DEFAULT,
                                      {1.0},
                                      "Log-distance reference distance in meters, up to which"
                                      " the path loss is free space.",
                                      std::numeric_limits<double>::min());
  }

  void registerPropagationModelStatistics(EMANE::NEMId id,
                                          EMANE::StatisticRegistrar & registrar)
  {
    calculations[id] =
      registrar.registerNumeric<std::uint64_t>("propagationmodel.logdistance.pathlossCalculations",
                                               EMANE::StatisticProperties::CLEARABLE,
                                               "Number of path loss calculations made by the"
                                               " log-distance propagation model.");
  }

  EMANE::PropagationModelAlgorithm * createPropagationModel(EMANE::NEMId id,
                                                           const EMANE::ConfigurationUpdate & update)
  {
    double dExponent{2.0};

    double dReferenceDistanceMeters{1.0};

    for(const auto & item : update)
      {
        if(item.first == EXPONENT)
          {
            dExponent = item.second[0].asDouble();
          }
        else if(item.first == REFERENCE_DISTANCE)
          {
            dReferenceDistanceMeters = item.second[0].asDouble();
          }
      }

    auto iter = calculations.find(id);

    return new LogDistancePropagationModelAlgorithm{dExponent,
                                                    dReferenceDistanceMeters,
                                                    iter != calculations.end() ? iter->second : nullptr};
  }
}
