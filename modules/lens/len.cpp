#include "len.h"
#include <iostream>
#include <algorithm>

LEN::LEN() {
    scanDevices();
}
LEN::~LEN() {
    disconnect();
}

void LEN::scanDevices() {
    DWORD numDevices = 0;
    int devRet = UsbGetNumDevices(&numDevices);
    m_numDevices = (std::min<DWORD>)(numDevices, static_cast<DWORD>(MAX_USB_DEVICES));

    std::cout << "UsbGetNumDevices ret = " << devRet << " numDevices = " << numDevices << std::endl;

    // 清空SN缓存
    for (int i = 0; i < MAX_USB_DEVICES; ++i) {
        m_snList[i].clear();
    }

    m_deviceList.clear();
    if (devRet == SUCCESS && m_numDevices > 0) {
        // 读取所有SN
        for (DWORD i = 0; i < m_numDevices; ++i) {
            char sn[260] = {0};
            int snRet = UsbGetSnDevice((uint16_t)i, sn);
            std::cout << "[SN INIT] index = " << i << " ret = " << snRet << " raw SN = " << sn << std::endl;

            if (snRet == SUCCESS && sn[0] != '\0') {
                m_snList[i] = std::string(sn);
            } else {
                m_snList[i] = "未知/读取失败";
            }
            m_deviceList.push_back(i);
        }
    } else {
        // 检测不到设备时的处理
        m_deviceList.push_back(0);
        m_numDevices = 1;
        m_snList[0] = "未知/读取失败";
    }
}

bool LEN::connect(int index) {
    if (m_connected) {
        disconnect();
    }

    int retval = UsbOpen((DWORD)index);
    if (retval != SUCCESS) {
        std::cout << "UsbOpen(" << index << ") failed: " << ErrorTxt(retval) << std::endl;
        return false;
    }

    retval = UsbSetConfig();
    if (retval != SUCCESS) {
        std::cout << "UsbSetConfig failed: " << ErrorTxt(retval) << std::endl;
        UsbClose();
        return false;
    }

    // 读取能力和状态
    uint16_t capabilities = 0;
    CapabilitiesRead(&capabilities);
    Status2ReadSet();

    m_withZoom = (capabilities & ZOOM_MASK) != 0;
    m_withFocus = (capabilities & FOCUS_MASK) != 0;
    m_withIris = (capabilities & IRIS_MASK) != 0;

    // 读取参数
    if (m_withZoom) {
        int ret = ZoomParameterReadSet();
        if (ret == SUCCESS) {
            ZoomCurrentAddrReadSet();
        }
    }
    if (m_withFocus) {
        int ret = FocusParameterReadSet();
        if (ret == SUCCESS) {
            FocusCurrentAddrReadSet();
        }
    }
    if (m_withIris) {
        int ret = IrisParameterReadSet();
        if (ret == SUCCESS) {
            IrisCurrentAddrReadSet();
        }
    }

    m_connected = true;
    m_currentDeviceIndex = index;
    return true;
}

void LEN::disconnect() {
    if (!m_connected) return;
    UsbClose();
    m_connected = false;
    m_withZoom = false;
    m_withFocus = false;
    m_withIris = false;
    m_currentDeviceIndex = -1;
}

bool LEN::initZoom() {
    if (!m_connected || !m_withZoom) return false;
    int ret = ZoomInit();
    if (ret != SUCCESS) {
        std::cout << "ZoomInit failed: " << ErrorTxt(ret) << std::endl;
        return false;
    }
    Status2ReadSet();
    ZoomCurrentAddrReadSet();
    return true;
}

bool LEN::initFocus() {
    if (!m_connected || !m_withFocus) return false;
    int ret = FocusInit();
    if (ret != SUCCESS) {
        std::cout << "FocusInit failed: " << ErrorTxt(ret) << std::endl;
        return false;
    }
    Status2ReadSet();
    FocusCurrentAddrReadSet();
    return true;
}

bool LEN::initIris() {
    if (!m_connected || !m_withIris) return false;
    int ret = IrisInit();
    if (ret != SUCCESS) {
        std::cout << "IrisInit failed: " << ErrorTxt(ret) << std::endl;
        return false;
    }
    Status2ReadSet();
    IrisCurrentAddrReadSet();
    return true;
}

bool LEN::setZoom(uint16_t addr) {
    if (!m_connected || !m_withZoom) return false;
    if ((status2 & ZOOM_MASK) != INIT_COMPLETED) return false;
    if (zoomMaxAddr <= zoomMinAddr) return false;

    int ret = ZoomMove(addr);
    if (ret == SUCCESS) {
        zoomCurrentAddr = addr;
    }
    return ret == SUCCESS;
}

bool LEN::setFocus(uint16_t addr) {
    if (!m_connected || !m_withFocus) return false;
    if ((status2 & FOCUS_MASK) != INIT_COMPLETED) return false;
    if (focusMaxAddr <= focusMinAddr) return false;

    int ret = FocusMove(addr);
    if (ret == SUCCESS) {
        focusCurrentAddr = addr;
    }
    return ret == SUCCESS;
}

bool LEN::setIris(uint16_t addr) {
    if (!m_connected || !m_withIris) return false;
    if ((status2 & IRIS_MASK) != INIT_COMPLETED) return false;
    if (irisMaxAddr <= irisMinAddr) return false;

    int ret = IrisMove(addr);
    if (ret == SUCCESS) {
        irisCurrentAddr = addr;
    }
    return ret == SUCCESS;
}

std::string LEN::getCurrentSN() const {
    // 1. 先做安全检查
    if (!m_connected) {
        return std::string("noconnect");
    }
    if (m_currentDeviceIndex < 0) {
        return std::string("nodevice");
    }
    return m_snList[static_cast<size_t>(m_currentDeviceIndex)];
}
