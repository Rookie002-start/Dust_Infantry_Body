#pragma message "Compiling Thread/Test"

#include "thread.hpp"
#include "Init_entry.hpp"
#include <zephyr/kernel.h>
#include "zephyr/zbus/zbus.h"
#include "vofa.hpp"

namespace thread::test {

static Thread<2048> thread_{};

static void Task(void*, void*, void*)
{
    const float rad_to_deg = 180.0f / 3.14159265f;
    for (;;)
    {
        printk("test\r\n");
        k_msleep(100);
    }
}

bool thread_init()
{
    return true;
}

bool thread_start()
{
    thread_.Start(Task, ThreadPrio::Low);
    return true;
}

REGISTER_INIT  (thread_init,  PreInit,   Low, "test_init");
REGISTER_THREAD(thread_start, PreThread, Low, "test_start");

}
