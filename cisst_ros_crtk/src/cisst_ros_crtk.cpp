// SPDX-License-Identifier: MIT OR LicenseRef-CISST
//
// Author(s):  Anton Deguet
// Created on: 2020-03-24
//
// (C) Copyright 2020-2024 Johns Hopkins University (JHU), All Rights Reserved.

#include <cisst_ros_crtk/cisst_ros_crtk.h>

void cisst_ros_crtk::get_crtk_command(const std::string & _full_command,
                                    std::string & _crtk_command)
{
    size_t pos = _full_command.find_last_of("/");
    if (pos == std::string::npos) {
        _crtk_command = _full_command;
    } else {
        _crtk_command = _full_command.substr(pos + 1);
    }
}
