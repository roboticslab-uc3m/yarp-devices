// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "LacqueyFetch.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue LacqueyFetch::getAxes(std::size_t & ax)
{
    int num;
    auto ret = getNumberOfMotorsRaw(&num);
    ax = static_cast<std::size_t>(num);
    return ret;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue LacqueyFetch::getAxisNameRaw(int axis, std::string & name)
{
    CHECK_JOINT(axis);
    name = m_name;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue LacqueyFetch::getJointTypeRaw(int axis, yarp::dev::JointTypeEnum & type)
{
    CHECK_JOINT(axis);
    type = yarp::dev::JointTypeEnum::VOCAB_JOINTTYPE_REVOLUTE;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------
