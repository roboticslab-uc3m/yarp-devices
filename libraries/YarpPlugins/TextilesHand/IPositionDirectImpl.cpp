// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "TextilesHand.hpp"

// ----------------------------------------------------------------------------------------

yarp::dev::ReturnValue TextilesHand::getAxes(std::size_t & ax)
{
    ax = 1;
    return yarp::dev::ReturnValue_ok;
}

// ----------------------------------------------------------------------------------------

yarp::dev::ReturnValue TextilesHand::setPosition(int j, double ref)
{
    if (j != 0) return yarp::dev::ReturnValue_error_input_out_of_bounds;

    char cmdByte[1];

    if (ref == 0.0)
    {
        cmdByte[0] = 'a';
    }
    else if (ref == 1.0)
    {
        cmdByte[0] = 'b';
    }
    else
    {
        return yarp::dev::ReturnValue_error_method_failed;
    }

    if (!iSerialDevice->send(cmdByte, 1))
    {
        return yarp::dev::ReturnValue_error_method_failed;
    }

    lastTarget = ref;
    return yarp::dev::ReturnValue_ok;
}

// ----------------------------------------------------------------------------------------

yarp::dev::ReturnValue TextilesHand::setPositions(const double * refs)
{
    return setPosition(0, refs[0]);
}

// ----------------------------------------------------------------------------------------

yarp::dev::ReturnValue TextilesHand::setPositions(int n_joint, const int * joints, const double * refs)
{
    return setPosition(joints[0], refs[0]);
}

// ----------------------------------------------------------------------------------------

yarp::dev::ReturnValue TextilesHand::getRefPosition(int joint, double * ref)
{
    *ref = lastTarget;
    return yarp::dev::ReturnValue_ok;
}

// ----------------------------------------------------------------------------------------

yarp::dev::ReturnValue TextilesHand::getRefPositions(double * refs)
{
    return getRefPosition(0, &refs[0]);
}

// ----------------------------------------------------------------------------------------

yarp::dev::ReturnValue TextilesHand::getRefPositions(int n_joint, const int * joints, double * refs)
{
    return getRefPosition(joints[0], &refs[0]);
}

// ----------------------------------------------------------------------------------------
