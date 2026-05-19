#include <iostream>
#include "./include/eu_harmonic.h"
#include <iomanip>
#include <mutex>
#include <thread>
#include <csignal>
#include <vector>
#include <map>
#ifdef WIN32
#include "Windows.h"
#endif

// 同步位置模式控制示例程序

void printHexArray(bool isSend, const unsigned char *data, size_t length)
{
    if (isSend)
        std::cout << "send:";
    else
        std::cout << "receive:";
    for (size_t i = 0; i < length; ++i)
        std::cout << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(data[i]) << " ";
    std::cout << std::endl;
}

std::mutex CoutMutex;
void sendCallback(huint8 devIndex, const harmonic_CanMsg *msg)
{
    std::unique_lock<std::mutex> locker(CoutMutex);
    std::cout << "[0x" << std::hex << msg->canId << std::dec << "]";
    printHexArray(true, msg->data, msg->len);
}

void receiveCallback(huint8 devIndex, const harmonic_CanMsg *msg)
{
    std::unique_lock<std::mutex> locker(CoutMutex);
    std::cout << "[0x" << std::hex << msg->canId << std::dec << "]";
    printHexArray(false, msg->data, msg->len);
}

void setPos(huint8 devIndex, unsigned id, int pos)
{
    huint8 data[4];
    data[0] = (unsigned)pos & 0x000000ff;
    data[1] = ((unsigned)pos & 0x0000ff00) >> 8;
    data[2] = ((unsigned)pos & 0x00ff0000) >> 16;
    data[3] = ((unsigned)pos & 0xff000000) >> 24;
    harmonic_writeCanData(devIndex, 0x200 + id, data, 4);
}

bool isQuit = false;
void signal_handler(int signal)
{
    isQuit = true;
}

int main()
{
#ifdef WIN32
    timeBeginPeriod(1);
#endif

    signal(SIGINT, signal_handler);
    huint8 devIndex = 0;
    if (HARMONIC_SUCCESS != harmonic_initDLL(harmonic_DeviceType_Canable, devIndex, harmonic_Baudrate_1000))
    {
        std::cout << "[error]test open failed!" << std::endl;
        return -1;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // harmonic_setSendDataCallBack(sendCallback);
    // harmonic_setReceiveDataCallBack(receiveCallback);

    std::vector<unsigned> idList = {2, 3};
    int reportMs = 100;
    int ctlMs = 4;
    bool isSync = 0;
    for (auto it = idList.begin(); it != idList.end(); ++it)
    {
        unsigned id = *it;
        if (HARMONIC_SUCCESS != harmonic_setTPDOCobId(devIndex, id, 0, (0x80 << 24) + 0x180 + id))
        {
            std::cout << "[error]" << "set cobid failed:  id:" << id << std::endl;
            harmonic_freeDLL(devIndex);
            return -1;
        }
        if (HARMONIC_SUCCESS != harmonic_setTPDOTransmitType(devIndex, id, 0, 0xFF))
        {
            std::cout << "[error]" << "setTPDOTransmitType failed:  id:" << id << std::endl;
            harmonic_freeDLL(devIndex);
            return -1;
        }
        if (HARMONIC_SUCCESS != harmonic_setTPDOEventTimer(devIndex, id, 0, reportMs))
        {
            std::cout << "[error]" << "setTPDOEventTimer failed:  id:" << id << std::endl;
            harmonic_freeDLL(devIndex);
            return -1;
        }
    }
    for (auto it = idList.begin(); it != idList.end(); ++it)
    {
        unsigned id = *it;
        harmonic_setLocalRPDOCobId(id - 1, (0x80 << 24) + 0x180 + id);
        harmonic_setLocalRPDOMaxMappedCount(id - 1, 0);
        harmonic_setLocalRPDOTransmitType(id - 1, 0xFF);
        harmonic_setLocalRPDOInhibitTime(id - 1, 0);
        harmonic_setLocalRPDOEventTimer(id - 1, reportMs);
        harmonic_setLocalRPDOSYNCStartValue(id - 1, 0);

        harmonic_setLocalRPDOMapped(id - 1, 0, (0x5000 << 16) + ((0x1 + id - 1) << 8) + 0x20);
        harmonic_setLocalRPDOMapped(id - 1, 1, (0x5002 << 16) + ((0x1 + id - 1) << 8) + 0x10);
        harmonic_setLocalRPDOMaxMappedCount(id - 1, 2);
        harmonic_setLocalRPDOCobId(id - 1, 0x180 + id);
    }

    for (auto it = idList.begin(); it != idList.end(); ++it)
    {
        unsigned id = *it;
        if (HARMONIC_SUCCESS != harmonic_setTPDOMapped(devIndex, id, 0, 0, (0x6064 << 16) + 0x20))
        {
            std::cout << "[error]" << "setTPDOMapped failed:  id:" << id << std::endl;
            harmonic_freeDLL(devIndex);
            return -1;
        }
        if (HARMONIC_SUCCESS != harmonic_setTPDOMapped(devIndex, id, 0, 1, (0x6077 << 16) + 0x10))
        {
            std::cout << "[error]" << "setTPDOMapped failed:  id:" << id << std::endl;
            harmonic_freeDLL(devIndex);
            return -1;
        }
        if (HARMONIC_SUCCESS != harmonic_setTPDOMaxMappedCount(devIndex, id, 0, 2))
        {
            std::cout << "[error]" << "setTPDOMaxMappedCount failed:  id:" << id << std::endl;
            harmonic_freeDLL(devIndex);
            return -1;
        }
        if (HARMONIC_SUCCESS != harmonic_setTPDOCobId(devIndex, id, 0, 0x180 + id))
        {
            std::cout << "[error]" << "setTPDOCobId failed:  id:" << id << std::endl;
            harmonic_freeDLL(devIndex);
            return -1;
        }
    }
    harmonic_setNodeState(devIndex, 0, harmonic_NMTState_Reset_Node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    harmonic_setNodeState(devIndex, 0, harmonic_NMTState_Start_Node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    huint8 type = isSync ? 1 : 0xff;
    for (auto it = idList.begin(); it != idList.end(); ++it)
    {
        unsigned id = *it;
        if (HARMONIC_SUCCESS != harmonic_setOperateMode(devIndex, id, harmonic_OperateMode_CyclicSyncPosition))
        {
            std::cout << "[error]" << "failed to set operator mode! id:" << id << std::endl;
            harmonic_freeDLL(devIndex);
            return -1;
        }
        if (HARMONIC_SUCCESS != harmonic_setInterpolationTimePeriodValue(devIndex, id, ctlMs))
        {
            std::cout << "[error]" << "failed to set operator interpolation time period! id:" << id << std::endl;
            harmonic_freeDLL(devIndex);
            return -1;
        }
        if (HARMONIC_SUCCESS != harmonic_setSyncCounter(devIndex, id, 0))
        {
            std::cout << "[error]" << "failed to set sync counter! id:" << id << std::endl;
            harmonic_freeDLL(devIndex);
            return -1;
        }
        if (HARMONIC_SUCCESS != harmonic_setRPDOCobId(devIndex, id, 0, (0x80 << 24) + 0x200 + id))
        {
            std::cout << "[error]" << "failed to set rpdo cobid! id:" << id << std::endl;
            harmonic_freeDLL(devIndex);
            return -1;
        }
        if (HARMONIC_SUCCESS != harmonic_setRPDOMaxMappedCount(devIndex, id, 0, 0))
        {
            std::cout << "[error]" << "failed to set max mapped count! id:" << id << std::endl;
            harmonic_freeDLL(devIndex);
            return -1;
        }
        if (HARMONIC_SUCCESS != harmonic_setRPDOTransmitType(devIndex, id, 0, type))
        {
            std::cout << "[error]" << "failed to set transmit type! id:" << id << std::endl;
            harmonic_freeDLL(devIndex);
            return -1;
        }
        if (HARMONIC_SUCCESS != harmonic_setRPDOMapped(devIndex, id, 0, 0, (0x607A << 16) + 0x20))
        {
            std::cout << "[error]" << "failed to set rpdo mapped! id:" << id << std::endl;
            harmonic_freeDLL(devIndex);
            return -1;
        }
        if (HARMONIC_SUCCESS != harmonic_setRPDOMaxMappedCount(devIndex, id, 0, 1))
        {
            std::cout << "[error]" << "failed to set rpdo max mapped! id:" << id << std::endl;
            harmonic_freeDLL(devIndex);
            return -1;
        }
        if (HARMONIC_SUCCESS != harmonic_setRPDOCobId(devIndex, id, 0, 0x200 + id))
        {
            std::cout << "[error]" << "failed to set rpdo cobid! id:" << id << std::endl;
            harmonic_freeDLL(devIndex);
            return -1;
        }
    }
    for (auto it = idList.begin(); it != idList.end(); ++it)
    {
        unsigned id = *it;

        if (HARMONIC_SUCCESS != harmonic_setControlword(devIndex, id, 0x06))
        {
            std::cout << "[error]" << "failed to set control word! id:" << id << std::endl;
            harmonic_freeDLL(devIndex);
            return -1;
        }
    }
    for (auto it = idList.begin(); it != idList.end(); ++it)
    {
        unsigned id = *it;
        if (HARMONIC_SUCCESS != harmonic_setControlword(devIndex, id, 0x07))
        {
            std::cout << "[error]" << "failed to set control word! id:" << id << std::endl;
            harmonic_freeDLL(devIndex);
            return -1;
        }
    }
    for (auto it = idList.begin(); it != idList.end(); ++it)
    {
        unsigned id = *it;
        if (HARMONIC_SUCCESS != harmonic_setControlword(devIndex, id, 0x0F))
        {
            std::cout << "[error]" << "failed to set controlword! id:" << id << std::endl;
            harmonic_freeDLL(devIndex);
            return -1;
        }
    }
    harmonic_setNodeState(devIndex, 0, harmonic_NMTState_Reset_Node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    harmonic_setNodeState(devIndex, 0, harmonic_NMTState_Start_Node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    std::map<unsigned, hint32> posMap;

    for (auto it = idList.begin(); it != idList.end(); ++it)
    {
        unsigned id = *it;
        if (HARMONIC_SUCCESS != harmonic_getActualPos(devIndex, id, &posMap[id]))
        {
            std::cout << "[error]" << "failed to set get Pos! id:" << id << std::endl;
            harmonic_freeDLL(devIndex);
            return -1;
        }
    }

    std::thread th = std::thread([&]()
                                 {
        while(!isQuit)
        {
            for (auto it = idList.begin(); it != idList.end(); ++it)
            {
                setPos(devIndex, *it, posMap[*it]);
                posMap[*it] += 1000;
                std::this_thread::sleep_for(std::chrono::milliseconds(4));
                // std::cout << posMap[*it] << std::endl;
            }
            if (isSync)
            {
                static const huint8 data[1] = {0};
                harmonic_writeCanData(devIndex, 0x80, data, 1); // 多个电机控制时只发送一个同步帧
            }
        } });
    th.join();
    harmonic_freeDLL(devIndex);
    return 0;
}
