//
// V2VApp.h
// KNUST V2V Project — AME 497
// Replaces TraCIDemo11p with V2V BSM + Haversine + TTC logic
//
#pragma once

#include <map>
#include <cmath>
#include "veins/modules/application/ieee80211p/DemoBaseApplLayer.h"
#include "veins/base/phyLayer/PhyToMacControlInfo.h"
#include "veins/modules/phy/DeciderResult80211.h"
#include "V2VMessage_m.h"

namespace veins {

// ── One row in the neighbour table ──────────────────────────
// Populated each time a BSM is received from another vehicle
struct NeighbourEntry {
    int    senderId;
    double lat;          // degrees (φ)
    double lon;          // degrees (λ)
    double speed;        // m/s
    double heading;      // degrees, 0=North clockwise
    double x, y;         // OMNeT++ local coords (m)
    double receiveTime;  // simTime() when BSM arrived (s)
    double distance;     // Haversine result (m)
    double vRelative;    // closing speed (m/s)
    double ttc;          // Time-to-Collision (s); -1 = not converging
};

// ── V2V Application module ───────────────────────────────────
class VEINS_API V2VApp : public DemoBaseApplLayer {

public:
    void initialize(int stage) override;
    void finish() override;

protected:
    // ── Veins hooks ─────────────────────────────────────────
    void onWSM(BaseFrame1609_4* wsm) override;
    void onWSA(DemoServiceAdvertisment* wsa) override;
    void handleSelfMsg(cMessage* msg) override;
    void handlePositionUpdate(cObject* obj) override;

private:
    // ── Parameters (read from omnetpp.ini) ──────────────────
    simtime_t beaconInterval;     // BSM send interval (s)
    simtime_t maxOffset;          // random jitter on first send (s)
    double    ttcWarningThresh;   // warn if TTC below this (s)
    double    commRange;          // ignore BSMs beyond this (m)

    // ── Internal state ───────────────────────────────────────
    cMessage* sendBeaconEvt = nullptr;
    int       bsmSerial     = 0;

    // Neighbour table: vehicle ID → latest BSM data + computed values
    std::map<int, NeighbourEntry> neighbourTable;

    // Own GPS (updated via handlePositionUpdate if TraCI provides it)
    double myLat = 0.0;
    double myLon = 0.0;

    // ── Core V2V methods ────────────────────────────────────

    /** Build and broadcast one BSM */
    void sendBSM();

    /** Receive BSM → update table → Haversine → TTC */
    void processBSM(V2VMessage* msg, double recvPower_dBm);

    /** Haversine formula: GPS degrees → distance in metres (eq. 1) */
    double haversine(double lat1, double lon1,
                     double lat2, double lon2) const;

    /** Closing speed between self and neighbour (m/s) (eq. 2 denominator) */
    double closingSpeed(const NeighbourEntry& nb) const;

    /** Log neighbour table to EV output */
    void printNeighbourTable() const;

    // -- Statistics: vectors (per-message) --------------------
        cOutVector distanceVec;
        cOutVector delayVec;
        cOutVector rssiVec;

        // -- Statistics: scalars -----------------------------------
        int recvCount = 0;   // total BSMs successfully received
};

} // namespace veins
