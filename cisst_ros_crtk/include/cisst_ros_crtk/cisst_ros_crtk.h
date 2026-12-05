// SPDX-License-Identifier: MIT OR LicenseRef-CISST
//
// Author(s):  Anton Deguet
// Created on: 2020-03-24
//
// (C) Copyright 2020-2024 Johns Hopkins University (JHU), All Rights Reserved.

#ifndef _cisst_ros_crtk_h
#define _cisst_ros_crtk_h

#include <string>
#include <cisstCommon/cmnUnits.h>

namespace cisst_ros_crtk
{
    const double bridge_provided_default_publish_period = 10.0 * cmn_ms;
    const double bridge_provided_default_tf_period = 20.0 * cmn_ms;

    /*! Extract the CRTK command from an mts command that might
      include a namespace.  E.g. if the full command is
      "gripper/measured_js", the corresponding crtk command is
      "measures_js" */
    void get_crtk_command(const std::string & _full_command,
                          std::string & _crtk_command);
}

#endif // _cisst_ros_crtk_h
