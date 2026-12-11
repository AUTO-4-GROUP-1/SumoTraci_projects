//
// V2VMessage.msg
// KNUST V2V Project — AME 497
// Basic Safety Message (BSM) definition
// Extends BaseFrame1609_4 for compatibility with Veins 802.11p stack
//

import veins.base.utils.Coord;
import veins.modules.messages.BaseFrame1609_4;
import veins.base.utils.SimpleAddress;

namespace veins;

packet V2VMessage extends BaseFrame1609_4 {

    // ── Sender identity ──────────────────────────────────────
    LAddress::L2Type senderAddress = -1;  // MAC-level address (kept for routing)
    
    int senderId;                          // logical vehicle ID

    // ── GPS position (decimal degrees) ──────────────────────
    // Used by receiver for Haversine distance calculation
    double senderLat;       // φ  (latitude,  degrees)
    double senderLon;       // λ  (longitude, degrees)

    // ── OMNeT++ local coordinates (metres) ──────────────────
    // Fallback when GPS not available; also used for heading vector
    double senderX;
    double senderY;

    // ── Kinematics ───────────────────────────────────────────
    double senderSpeed;     // m/s  — used as v_self or v_neighbour in TTC
    double senderHeading;   // degrees, 0 = North, clockwise

    // ── Timestamp ────────────────────────────────────────────
    double sendTime;        // simTime() at transmission (s)

    // ── Serial / sequence ────────────────────────────────────
    int serial = 0;         // BSM sequence number (increments per vehicle)
}
