// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "TechnosoftIposBase.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getAxisNameRaw(int axis, std::string & name)
{
    CHECK_JOINT(axis);
    name = params.m_name;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getJointTypeRaw(int axis, yarp::dev::JointTypeEnum & type)
{
    CHECK_JOINT(axis);
    type = static_cast<yarp::dev::JointTypeEnum>(jointType);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------
