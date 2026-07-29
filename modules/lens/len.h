#ifndef LEN_H
#define LEN_H

#include <string>
#include <vector>
#include <cstdint>

// 直接引用你原来的C库
extern "C" {
#include "LensCtrl.h"
#include "LensConnect.h"
//使用待定
}

class LEN {
public:
    LEN();
    ~LEN();

    // 设备扫描
    void scanDevices();

    // 连接/断开
    bool connect(int index);
    void disconnect();

    // 初始化
    bool initZoom();
    bool initFocus();
    bool initIris();

    // 绝对位置控制
    bool setZoom(uint16_t addr);
    bool setFocus(uint16_t addr);
    bool setIris(uint16_t addr);

    // 获取状态
    bool isConnected() const { return m_connected; }
    bool hasZoom() const { return m_withZoom; }
    bool hasFocus() const { return m_withFocus; }
    bool hasIris() const { return m_withIris; }
    std::string getCurrentSN() const;
    int getDeviceCount() const { return m_deviceList.size(); }

    // 获取参数
    uint16_t getZoomMin() const { return zoomMinAddr; }
    uint16_t getZoomMax() const { return zoomMaxAddr; }
    uint16_t getZoomCurrent() const { return zoomCurrentAddr; }
    uint16_t getFocusMin() const { return focusMinAddr; }
    uint16_t getFocusMax() const { return focusMaxAddr; }
    uint16_t getFocusCurrent() const { return focusCurrentAddr; }
    uint16_t getIrisMin() const { return irisMinAddr; }
    uint16_t getIrisMax() const { return irisMaxAddr; }
    uint16_t getIrisCurrent() const { return irisCurrentAddr; }

private:
    static const int MAX_USB_DEVICES = 4;
    std::string m_snList[MAX_USB_DEVICES];
    DWORD m_numDevices = 0;
    std::vector<int> m_deviceList;

    bool m_connected = false;
    bool m_withZoom = false;
    bool m_withFocus = false;
    bool m_withIris = false;
    int m_currentDeviceIndex = -1;
};

#endif // LEN_H
