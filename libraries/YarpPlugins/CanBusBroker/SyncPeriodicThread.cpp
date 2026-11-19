// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "SyncPeriodicThread.hpp"

#include <cmath> // std::modf

#include <yarp/os/SystemClock.h>

using namespace roboticslab;

// -----------------------------------------------------------------------------

SyncPeriodicThread::SyncPeriodicThread(std::vector<SingleBusBroker *> & _brokers, FutureTaskFactory * _taskFactory)
    : yarp::os::PeriodicThread(1.0, yarp::os::ShouldUseSystemClock::Yes, yarp::os::PeriodicThreadClock::Absolute),
      brokers(_brokers),
      taskFactory(_taskFactory)
{}

// -----------------------------------------------------------------------------

SyncPeriodicThread::~SyncPeriodicThread()
{
    if (!syncPort.isClosed())
    {
        syncPort.interrupt();
        syncPort.close();
    }

    delete taskFactory;
}

// -----------------------------------------------------------------------------

bool SyncPeriodicThread::openPort(const std::string & name)
{
    syncPort.setWriteOnly();
    return syncPort.open(name);
}

// -----------------------------------------------------------------------------

void SyncPeriodicThread::run()
{
    auto now = yarp::os::SystemClock::nowSystem();
    auto task = taskFactory->createTask();

    for (auto * broker : brokers)
    {
        task->add([broker, now]
            {
                for (auto * handle : broker->getReader()->getHandles())
                {
                    handle->synchronize(now);
                }

                broker->getWriter()->getDelegate()->prepareMessage({0x80, 0, nullptr}); // SYNC
                broker->getWriter()->flush();
                return true;
            });
    }

    task->dispatch();

    if (!syncPort.isClosed())
    {
        double sec;
        double nsec = std::modf(now, &sec) * 1e9;

        syncPort.prepare() = {
            yarp::os::Value(static_cast<std::int32_t>(sec)),
            yarp::os::Value(static_cast<std::int32_t>(nsec))
        };

        syncPort.write(true);
    }

    if (syncObserver)
    {
        syncObserver->notify(now);
    }
}

// -----------------------------------------------------------------------------
