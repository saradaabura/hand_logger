#include "bluetooth.h"
#include <NimBLEDevice.h>

#define BLE_SERVICE_UUID \
"6E400001-B5A3-F393-E0A9-E50E24DCCA9E"

#define BLE_RX_UUID \
"6E400002-B5A3-F393-E0A9-E50E24DCCA9E"

#define BLE_TX_UUID \
"6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

static NimBLEServer* bleServer = nullptr;

static NimBLECharacteristic* bleTX = nullptr;

static volatile bool bleSubscribed = false;

static bool bleInitialized = false;
static bool bleEnabled = false;

class BLECallbacks : public NimBLECharacteristicCallbacks
{
    void onSubscribe(
        NimBLECharacteristic* characteristic,
        NimBLEConnInfo& connInfo,
        uint16_t subValue
    ) override
    {
        bleSubscribed = (subValue & 0x01) != 0;

        Serial.println(
            bleSubscribed
                ? "BLE Notify Enabled"
                : "BLE Notify Disabled"
        );
    }
};

void Bluetooth_begin()
{
    if (bleInitialized) return;

    Serial.println();
    Serial.println("===== BLE INITIALIZATION =====");

    if (!NimBLEDevice::init("GPS-LOGGER"))
    {
        Serial.println("BLE init failed");
        return;
    }

    NimBLEDevice::setMTU(185);

    bleServer = NimBLEDevice::createServer();

    NimBLEService* service =
        bleServer->createService(BLE_SERVICE_UUID);

    bleTX = service->createCharacteristic(
        BLE_TX_UUID,
        NIMBLE_PROPERTY::NOTIFY
    );

    bleTX->setCallbacks(new BLECallbacks());

    service->createCharacteristic(
        BLE_RX_UUID,
        NIMBLE_PROPERTY::WRITE |
        NIMBLE_PROPERTY::WRITE_NR
    );

    bool serverOK = bleServer->start();

    Serial.printf(
        "Server Start: %s\n",
        serverOK ? "OK" : "FAILED"
    );

    NimBLEAdvertising* advertising =
        NimBLEDevice::getAdvertising();

    advertising->enableScanResponse(true);

    bool uuidOK =
        advertising->addServiceUUID(BLE_SERVICE_UUID);

    bool nameOK =
        advertising->setName("GPS-LOGGER");

    Serial.printf(
        "Service UUID: %s\n",
        uuidOK ? "OK" : "FAILED"
    );

    Serial.printf(
        "Device Name: %s\n",
        nameOK ? "OK" : "FAILED"
    );

    bool advOK = advertising->start();
    bleInitialized = true;
    bleEnabled = true;

    Serial.printf(
        "Advertising: %s\n",
        advOK ? "STARTED" : "FAILED"
    );

    Serial.printf(
        "Advertising State: %s\n",
        advertising->isAdvertising() ? "ACTIVE" : "INACTIVE"
    );

    Serial.println("==============================");
}

void Bluetooth_sendNMEA(const String& sentence)
{
    if (!bleEnabled || !bleInitialized ||
        bleServer == nullptr || bleTX == nullptr ||
        bleServer->getConnectedCount() == 0 || !bleSubscribed)
        return;

    if (sentence.length() == 0)
        return;

    // MTU 185なら通常のNMEAセンテンス(約80文字)は1回のNotifyで送れる。
    size_t maxChunk = (size_t)NimBLEDevice::getMTU();
    if (maxChunk > 3) maxChunk -= 3;
    else maxChunk = 20;

    const uint8_t* data = reinterpret_cast<const uint8_t*>(sentence.c_str());
    size_t length = sentence.length();
    size_t offset = 0;

    while (offset < length)
    {
        size_t chunk = length - offset;
        if (chunk > maxChunk) chunk = maxChunk;

        if (!bleTX->notify(data + offset, chunk))
        {
            Serial.println("BLE NMEA Notify Failed");
            return;
        }

        offset += chunk;
        if (offset < length)
            delay(2);
    }
}

void Bluetooth_setEnabled(bool enabled)
{
    if (enabled)
    {
        if (!bleInitialized)
            Bluetooth_begin();
        return;
    }

    if (bleInitialized && NimBLEDevice::isInitialized())
    {
        NimBLEAdvertising* advertising = NimBLEDevice::getAdvertising();
        if (advertising)
            advertising->stop();

        // BLEホストを停止する。再度ONにするとBluetooth_begin()で再初期化する。
        NimBLEDevice::deinit(true);
    }

    bleServer = nullptr;
    bleTX = nullptr;
    bleSubscribed = false;
    bleInitialized = false;
    bleEnabled = false;
}

bool Bluetooth_isEnabled()
{
    return bleEnabled;
}
