package project_v;

import org.car2x.veins.modules.application.ieee80211p.DemoBaseApplLayer;

simple V2VApp extends DemoBaseApplLayer {
    @class(veins::V2VApp);
    @display("i=block/app2");

    beaconInterval = default(0.5s);
    double maxOffset @unit(s) = default(0.02s);
    headerLength  = default(88bit);
    double ttcWarningThresh @unit(s) = default(3.0s);
    double commRange @unit(m) = default(250m);
}
