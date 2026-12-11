//
// V2VApp.cc
// KNUST V2V Project — AME 497
// Replaces TraCIDemo11p with V2V BSM broadcast + Haversine + TTC logic
//

#include "V2VApp.h"
#include "V2VMessage_m.h"

using namespace veins;

Define_Module(veins::V2VApp);

// ── Constants ────────────────────────────────────────────────
static const double EARTH_RADIUS_M = 6371000.0;  // metres (R in eq. 1)
static const double DEG2RAD        = M_PI / 180.0;

//=============================================================
// initialize
//=============================================================
void V2VApp::initialize(int stage)
{
    DemoBaseApplLayer::initialize(stage);

    if (stage == 0) {
        // Read parameters from omnetpp.ini / NED
        beaconInterval   = par("beaconInterval").doubleValue();
        maxOffset        = par("maxOffset").doubleValue();
        ttcWarningThresh = par("ttcWarningThresh").doubleValue();
        commRange        = par("commRange").doubleValue();

        bsmSerial = 0;

        // Schedule first BSM with random offset so vehicles don't
        // all transmit at exactly t=0  (matches your maxOffset=0.02s)
        sendBeaconEvt = new cMessage("sendBeaconEvt");
        scheduleAt(simTime() + uniform(0, maxOffset), sendBeaconEvt);

        EV << "[V2VApp] Node " << myId << " initialised."
           << " beaconInterval=" << beaconInterval
           << "s  TTCthresh=" << ttcWarningThresh << "s\n";

        distanceVec.setName("distance");
        delayVec.setName("delay");
        rssiVec.setName("rssi_dBm");

    }
}

//=============================================================
// finish — record stats
//=============================================================
void V2VApp::finish()
{
    DemoBaseApplLayer::finish();
    recordScalar("neighboursDetected", (double)neighbourTable.size());
    recordScalar("sentBSMs", bsmSerial);
    recordScalar("recvBSMs", recvCount);
}

//=============================================================
// handleSelfMsg — periodic BSM transmission
//=============================================================
void V2VApp::handleSelfMsg(cMessage* msg)
{
    if (msg == sendBeaconEvt) {
        sendBSM();
        scheduleAt(simTime() + beaconInterval, sendBeaconEvt);
    }
    else {
        DemoBaseApplLayer::handleSelfMsg(msg);
    }
}

//=============================================================
// sendBSM — build and broadcast a Basic Safety Message
//=============================================================
void V2VApp::sendBSM()
{
    V2VMessage* bsm = new V2VMessage("BSM");

    // ── Identity ─────────────────────────────────────────────
    bsm->setSenderId(myId);
    bsm->setSenderAddress(myId);
    bsm->setSerial(bsmSerial++);

    // ── Local coordinates (metres) ───────────────────────────
    Coord pos = mobility->getPositionAt(simTime());
    bsm->setSenderX(pos.x);
    bsm->setSenderY(pos.y);

    // ── GPS (degrees) ─────────────────────────────────────────
    // If your SUMO net has real GPS projection, uncomment:
    //   bsm->setSenderLat(mobility->getCurrentPosition().lat);
    //   bsm->setSenderLon(mobility->getCurrentPosition().lon);
    // For now, store local coords in lat/lon fields as fallback:
    bsm->setSenderLat(myLat);
    bsm->setSenderLon(myLon);

    // ── Kinematics ───────────────────────────────────────────
    bsm->setSenderSpeed(mobility->getSpeed());
    auto*  traci  = check_and_cast<TraCIMobility*>(mobility);
    double myHdg  = 90.0 - (traci->getHeading().getRad() * (180.0 / M_PI));
    bsm->setSenderHeading(myHdg);

    // ── Timestamp ────────────────────────────────────────────
    bsm->setSendTime(simTime().dbl());

    // ── WAVE frame parameters (header, channel, etc.) ────────
    populateWSM(bsm);

    sendDown(bsm);

    EV << "[V2VApp] Node " << myId << " sent BSM #" << bsmSerial
       << " at t=" << simTime() << "\n";
}

//=============================================================
// onWSM — called when a BSM arrives from another vehicle
//=============================================================
void V2VApp::onWSM(BaseFrame1609_4* frame)
{
    V2VMessage* bsm = dynamic_cast<V2VMessage*>(frame);
    if (bsm) {
        double recvPower_dBm = 0.0;
        DeciderResult* dr = PhyToMacControlInfo::getDeciderResult(frame);
        if (dr) {
            auto* dr80211 = dynamic_cast<DeciderResult80211*>(dr);
            if (dr80211) {
                recvPower_dBm = dr80211->getRecvPower_dBm();
            }
        }
        processBSM(bsm, recvPower_dBm);
    }
}

//=============================================================
// processBSM — core V2V logic
//   Step 1: store/update neighbour table
//   Step 2: Haversine distance  (equation 1)
//   Step 3: closing speed       (equation 2 denominator)
//   Step 4: TTC = d / v_rel     (equation 2)
//   Step 5: collision warning if TTC < threshold
//=============================================================
void V2VApp::processBSM(V2VMessage* msg, double recvPower_dBm)
{
    int id = msg->getSenderId();

    // ── Step 1: Update neighbour table ───────────────────────
    NeighbourEntry& nb = neighbourTable[id];
    nb.senderId    = id;
    nb.lat         = msg->getSenderLat();
    nb.lon         = msg->getSenderLon();
    nb.speed       = msg->getSenderSpeed();
    nb.heading     = msg->getSenderHeading();
    nb.x           = msg->getSenderX();
    nb.y           = msg->getSenderY();
    nb.receiveTime = simTime().dbl();

    // ── Step 2: Distance ─────────────────────────────────────
    double dist;
    if (myLat != 0.0 && nb.lat != 0.0) {
        // Real GPS available → use Haversine (equation 1)
        dist = haversine(myLat, myLon, nb.lat, nb.lon);
    }
    else {
        // Fallback: Euclidean distance using local XY coords
        Coord myPos = mobility->getPositionAt(simTime());
        double dx = nb.x - myPos.x;
        double dy = nb.y - myPos.y;
        dist = std::sqrt(dx * dx + dy * dy);
    }
    nb.distance = dist;

    // -- Statistics: record this reception --------------------
        recvCount++;
        double delay = simTime().dbl() - msg->getSendTime();
        distanceVec.record(dist);
        delayVec.record(delay);
        rssiVec.record(recvPower_dBm);

    // Ignore vehicles outside communication range
    if (dist > commRange) {
        EV << "[V2VApp] Node " << id << " out of range ("
           << dist << "m > " << commRange << "m). Skipping TTC.\n";
        nb.ttc = -1;
        return;
    }

    // ── Step 3: Closing speed (v_relative) ───────────────────
    double vRel = closingSpeed(nb);
    nb.vRelative = vRel;

    // ── Step 4: TTC = d_actual / v_relative (equation 2) ─────
    if (vRel > 0.1) {               // 0.1 m/s deadband — avoid div/0
        nb.ttc = dist / vRel;
    }
    else {
        nb.ttc = -1.0;              // vehicles diverging or same speed
    }

    // ── Step 5: Collision warning ─────────────────────────────
    EV << "[V2VApp] Node " << myId << " ← Node " << id
       << "  dist=" << dist << "m"
       << "  v_rel=" << vRel << "m/s"
       << "  TTC=" << nb.ttc << "s\n";

    if (nb.ttc > 0 && nb.ttc < ttcWarningThresh) {
        EV << "*** COLLISION WARNING: Node " << myId
           << " → Node " << id
           << "  TTC=" << nb.ttc << "s  dist=" << dist << "m ***\n";

        // Visual indicator in Qtenv
        findHost()->getDisplayString().setTagArg("i", 1, "red");
    }
    else {
        findHost()->getDisplayString().setTagArg("i", 1, "green");
    }

    printNeighbourTable();
}

//=============================================================
// haversine — equation (1) from project report
//   Inputs : decimal degrees
//   Output : great-circle distance in metres
//
//   d = 2R · arcsin( sqrt( sin²(Δφ/2) + cos(φ1)·cos(φ2)·sin²(Δλ/2) ) )
//=============================================================
double V2VApp::haversine(double lat1, double lon1,
                          double lat2, double lon2) const
{
    double phi1    = lat1 * DEG2RAD;              // φ1
    double phi2    = lat2 * DEG2RAD;              // φ2
    double dPhi    = (lat2 - lat1) * DEG2RAD;    // Δφ
    double dLambda = (lon2 - lon1) * DEG2RAD;    // Δλ

    double sinDPhi    = std::sin(dPhi    / 2.0);
    double sinDLambda = std::sin(dLambda / 2.0);

    // a = sin²(Δφ/2) + cos(φ1)·cos(φ2)·sin²(Δλ/2)
    double a = sinDPhi * sinDPhi
             + std::cos(phi1) * std::cos(phi2)
             * sinDLambda * sinDLambda;

    // d = 2R · arcsin(√a)
    return 2.0 * EARTH_RADIUS_M * std::asin(std::sqrt(a));
}

//=============================================================
// closingSpeed — projects velocity vectors onto the
//   vehicle-to-vehicle axis, returns the converging component
//=============================================================
double V2VApp::closingSpeed(const NeighbourEntry& nb) const
{
    Coord  myPos = mobility->getPositionAt(simTime());
    double mySpd = mobility->getSpeed();
    auto*  traci  = check_and_cast<TraCIMobility*>(mobility);
    double myHdg  = 90.0 - (traci->getHeading().getRad() * (180.0 / M_PI));

    // Unit vector from self to neighbour
    double dx = nb.x - myPos.x;
    double dy = nb.y - myPos.y;
    double d  = std::sqrt(dx * dx + dy * dy);
    if (d < 1e-3) return 0.0;
    double ux = dx / d;
    double uy = dy / d;

    // Velocity components (heading: 0=North, clockwise → standard XY)
    double myVx = mySpd * std::sin(myHdg * DEG2RAD);
    double myVy = -mySpd * std::cos(myHdg * DEG2RAD);
    double nbVx = nb.speed * std::sin(nb.heading * DEG2RAD);
    double nbVy = -nb.speed * std::cos(nb.heading * DEG2RAD);

    // Closing speed = projection of relative velocity onto unit vector
    double closing = (myVx - nbVx) * ux + (myVy - nbVy) * uy;

    return (closing > 0.0) ? closing : 0.0;  // positive = converging
}

//=============================================================
// onWSA — service advertisement (kept for MAC compatibility)
//=============================================================
void V2VApp::onWSA(DemoServiceAdvertisment* wsa)
{
    // Not used in this V2V safety application
    // Channel switching / SCH service not required for BSM broadcast
}

//=============================================================
// handlePositionUpdate — called by TraCI on every SUMO step
//=============================================================
void V2VApp::handlePositionUpdate(cObject* obj)
{
    DemoBaseApplLayer::handlePositionUpdate(obj);

    // If your SUMO .net.xml has real GPS projection, update here:
    // auto* traci = check_and_cast<TraCIMobility*>(mobility);
    // myLat = traci->getLatitude();
    // myLon = traci->getLongitude();
}

//=============================================================
// printNeighbourTable — EV log output
//=============================================================
void V2VApp::printNeighbourTable() const
{
    EV << "+--------------------------------------------------+\n";
    EV << "| Neighbour Table — Node " << myId
       << "  t=" << simTime() << "\n";
    EV << "| ID  | Dist(m) | Speed(m/s) | Heading | TTC(s)  |\n";
    EV << "+-----+---------+------------+---------+---------+\n";
    for (auto& [id, nb] : neighbourTable) {
        EV << "| " << id
           << " | " << nb.distance
           << " | " << nb.speed
           << " | "  << nb.heading
           << " | " << nb.ttc << "\n";
    }
    EV << "+--------------------------------------------------+\n";
}
