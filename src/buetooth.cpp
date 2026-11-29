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

static bool bleHeaderSent = false;

static uint32_t lastBLESend = 0;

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

static bool BLE_notifyText(const String& text)
{
    if (!bleTX || !bleSubscribed)
        return false;

    const uint8_t* data =
        reinterpret_cast<const uint8_t*>(text.c_str());

    size_t length = text.length();

    size_t offset = 0;

    while (offset < length)
    {
        size_t remaining = length - offset;

        size_t chunkSize =
            (remaining > 20) ? 20 : remaining;

        bool result = bleTX->notify(
            data + offset,
            chunkSize
        );

        if (!result)
        {
            Serial.println("BLE Notify Failed");
            return false;
        }

        offset += chunkSize;

        delay(10);
    }

    return true;
}

void Bluetooth_begin()
{
    Serial.println();
    Serial.println("===== BLE INITIALIZATION =====");

    NimBLEDevice::init("GPS-LOGGER");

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

static const char CSV_HEADER[] =
    "datetime,latitude,longitude,altitude,"
    "speed_kmh,course,satellites\r\n";

void Bluetooth_update(bool gpsValid, const String& gpsFields)
{
    if (bleServer == nullptr ||
        bleServer->getConnectedCount() == 0 ||
        !bleSubscribed)
    {
        bleHeaderSent = false;
        return;
    }

    if (!gpsValid)
        return;

    if (millis() - lastBLESend < 1000)
        return;

    lastBLESend = millis();

    if (!bleHeaderSent)
    {
        if (BLE_notifyText(String(CSV_HEADER)))
        {
            bleHeaderSent = true;
            Serial.println("BLE CSV Header Sent");
        }
        return;
    }

    String csv = gpsFields + "\r\n";

    if (BLE_notifyText(csv))
    {
        Serial.print("BLE TX: ");
        Serial.print(csv);
    }
}
