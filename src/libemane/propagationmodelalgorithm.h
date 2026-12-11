/*
 * Copyright (c) 2013,2025 - Adjacent Link LLC, Bridgewater, New Jersey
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
 * * Neither the name of Adjacent Link LLC nor the names of its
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

#ifndef EMANEPHYPROPAGATIONMODELALGORITHM_HEADER_
#define EMANEPHYPROPAGATIONMODELALGORITHM_HEADER_

#include "emane/types.h"
#include "emane/events/pathloss.h"
#include "emane/events/pathlossex.h"
#include "emane/frequencysegment.h"
#include "emane/configurationupdate.h"

#include <vector>
#include <utility>

namespace EMANE
{
  class LocationInfo;

  class PropagationModelAlgorithm
  {
  public:
    virtual ~PropagationModelAlgorithm(){};

    virtual void update(const Events::Pathlosses &){};

    virtual void update(const Events::PathlossExs &){};

    virtual std::pair<std::vector<double>, bool>
    operator()(NEMId src,
               const LocationInfo & locationInfo,
               const FrequencySegments & segments) = 0;

  protected:
    PropagationModelAlgorithm() = default;
  };

  class ConfigurationRegistrar;
  class StatisticRegistrar;
}

// The entry points of a propagation model plugin, libpropagationmodel<name>.so,
// found in LD_LIBRARY_PATH or in the directory libemane is installed in, and
// selected with propagationmodel=<name>. createPropagationModel is required and
// the two registration functions are optional. Every NEM registers the items
// and statistics of every plugin found, whether it selects the plugin or not,
// so each name a plugin registers begins propagationmodel.<name>., and none of
// its items is required. A plugin whose registration fails can be selected by
// no NEM.
extern "C"
{
  EMANE::PropagationModelAlgorithm * createPropagationModel(EMANE::NEMId id,
                                                           const EMANE::ConfigurationUpdate & update);

  void registerPropagationModelConfiguration(EMANE::NEMId id,
                                             EMANE::ConfigurationRegistrar & registrar);

  void registerPropagationModelStatistics(EMANE::NEMId id,
                                          EMANE::StatisticRegistrar & registrar);
}

#endif // EMANEPHYPROPAGATIONMODELALGORITHM_HEADER_
