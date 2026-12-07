/*
 Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 SPDX-License-Identifier: BSD-3-Clause-Clear
*/

#include "LcaLiaVtsTestSuite.h"
#include <iostream>
#include <vector>
#include <string>
#include <semaphore.h>
#include <unistd.h>
#include <atomic>
#include <chrono>
#include <iomanip>
#include <algorithm>
#include <functional>
#include "LocationClientApi.h"
#include "LocationIntegrationApi.h"

using namespace location_client;
using namespace location_integration;

// ---------------------------------------------------------------------------
// Structures and Helpers
// ---------------------------------------------------------------------------

struct VtsResult {
    std::string id;
    bool passed;
    std::string notes;

    VtsResult() = default;
    VtsResult(const std::string& i, bool p, const std::string& n)
        : id(i), passed(p), notes(n) {}
};

struct VtsCtx {
    sem_t sem;
    std::atomic<bool> passed;
    std::string notes;
    bool gnssSvReceived;
    std::vector<GnssSv> svList;
    bool measReceived;
    GnssMeasurements lastMeas;

    VtsCtx() : passed(false), gnssSvReceived(false), measReceived(false) {
        sem_init(&sem, 0, 0);
    }
    ~VtsCtx() {
        sem_destroy(&sem);
    }
};

static void printResults(const std::vector<VtsResult>& results) {
    std::cout << "\n" << std::string(80, '-') << "\n";
    std::cout << std::left << std::setw(20) << "Test ID"
              << std::setw(20) << "Result"
              << "Notes\n";
    std::cout << std::string(80, '-') << "\n";

    int passedCount = 0;
    for (const auto& r : results) {
        std::cout << std::left << std::setw(20) << r.id
                  << std::setw(20) << (r.passed ? "PASS" : "FAIL")
                  << r.notes << "\n";
        if (r.passed) passedCount++;
    }
    std::cout << std::string(80, '-') << "\n";
    std::cout << "Summary: " << passedCount << " / " << results.size() << " tests passed\n";
    std::cout << std::string(80, '-') << "\n\n";
}
static void onResponseCb(LocationResponse /*resp*/) {}

static VtsResult runConstellationBlacklistTest(
    const std::string& testId,
    GnssConstellationType constellationType,
    const std::string& constellationName)
{
    VtsResult res(testId, false, "");

    std::atomic<bool> configDone{false};
    std::atomic<bool> gotFinalFix{false};
    std::atomic<bool> collectSv{false};
    std::atomic<bool> svSeen{false};

    sem_t configSem;
    sem_t fixSem;
    sem_init(&configSem, 0, 0);
    sem_init(&fixSem, 0, 0);

    LocConfigPriorityMap priorityMap;
    LocIntegrationCbs intCbs{};
    intCbs.configCb = [&](LocConfigTypeEnum, LocIntegrationResponse) {
        configDone = true;
        sem_post(&configSem);
    };

    LocationIntegrationApi lia(priorityMap, intCbs);

    LocConfigBlacklistedSvIdList blacklist;
    GnssSvIdInfo svInfo{};
    svInfo.constellation = constellationType;
    svInfo.svId = 0;   // blacklist all SVs in this constellation
    blacklist.push_back(svInfo);

    if (!lia.configConstellations(&blacklist)) {
        sem_destroy(&configSem);
        sem_destroy(&fixSem);
        res.notes = "FAIL: configConstellations failed";
        return res;
    }

    // wait for config callback here if your implementation needs it
    {
        struct timespec ts{};
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_sec += 5;   // wait up to 5 seconds for config callback
        if (sem_timedwait(&configSem, &ts) != 0) {
            sem_destroy(&configSem);
            sem_destroy(&fixSem);
            res.notes = "FAIL: config callback timeout";
            return res;
        }
    }

    LocationClientApi lca([](LocationCapabilitiesMask){});
    GnssReportCbs reportCbs{};

    // Wait for final fix first, then start collecting SVs
    reportCbs.gnssLocationCallback = [&](const GnssLocation& loc) {
        if (loc.sessionStatus == LOC_SESS_SUCCESS) {
            gotFinalFix = true;
            collectSv = true;
            sem_post(&fixSem);
        }
    };

    reportCbs.gnssSvCallback = [&](const std::vector<GnssSv>& svs) {
        if (!collectSv.load()) {
            return;   // ignore SVs until first final fix
        }

        for (const auto& sv : svs) {
            if (sv.type == constellationType) {
                svSeen = true;
            }
        }
    };

    if (!lca.startPositionSession(100, reportCbs, onResponseCb)) {
        sem_destroy(&configSem);
        sem_destroy(&fixSem);
        res.notes = "FAIL: startPositionSession failed";
        return res;
    }

    // Wait for first final fix before stopping the session
    {
        struct timespec ts{};
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_sec += 90;   // allow enough time for final fix
        if (sem_timedwait(&fixSem, &ts) != 0) {
            lca.stopPositionSession();
            sem_destroy(&configSem);
            sem_destroy(&fixSem);
            res.notes = "FAIL: final fix timeout";
            return res;
        }
    }

    // let the session run for a few more seconds after final fix
    usleep(5000000);  // 5 seconds

    lca.stopPositionSession();

    // evaluate svSeen after stop
    if (svSeen.load()) {
        sem_destroy(&configSem);
        sem_destroy(&fixSem);
        res.notes = "FAIL: " + constellationName + " SVs still visible after blacklist";
        return res;
    }

    sem_destroy(&configSem);
    sem_destroy(&fixSem);
    res.passed = true;
    res.notes = "PASS: No " + constellationName + " SVs found after final fix";
    return res;
}

static VtsResult test_VTS_CONF_001() {
    return runConstellationBlacklistTest(
        "VTS-CONF-001",
        GNSS_CONSTELLATION_TYPE_GLONASS,
        "GLONASS");
}

static VtsResult test_VTS_CONF_002() {
    return runConstellationBlacklistTest(
        "VTS-CONF-002",
        GNSS_CONSTELLATION_TYPE_GALILEO,
        "GALILEO");
}

static VtsResult test_VTS_CONF_003() {
    return runConstellationBlacklistTest(
        "VTS-CONF-003",
        GNSS_CONSTELLATION_TYPE_BEIDOU,
        "BEIDOU");
}

static VtsResult test_VTS_CONF_004() {
    return runConstellationBlacklistTest(
        "VTS-CONF-004",
        GNSS_CONSTELLATION_TYPE_QZSS,
        "QZSS");
}
static VtsResult test_VTS_CONF_005() {
    return runConstellationBlacklistTest(
        "VTS-CONF-005",
        GNSS_CONSTELLATION_TYPE_NAVIC,
        "NAVIC");
}
static VtsResult test_VTS_CONF_006() {
    return runConstellationBlacklistTest(
        "VTS-CONF-006",
        GNSS_CONSTELLATION_TYPE_SBAS,
        "SBAS");
}
static VtsResult test_VTS_CONF_007_GPS_BLACKLIST_NOT_SUPPORTED() {
    VtsResult res("VTS-CONF-007", false, "");

    LocConfigPriorityMap priorityMap;
    std::atomic<bool> gotConfigCb{false};
    std::atomic<int>  cbErr{-1};

    LocIntegrationCbs intCbs{};
    intCbs.configCb = [&](LocConfigTypeEnum /*type*/, LocIntegrationResponse response) {
        gotConfigCb = true;
        cbErr = static_cast<int>(response);
    };

    LocationIntegrationApi lia(priorityMap, intCbs);

    LocConfigBlacklistedSvIdList blacklist;
    GnssSvIdInfo gpsInfo{};
    gpsInfo.constellation = GNSS_CONSTELLATION_TYPE_GPS;
    gpsInfo.svId = 0;
    blacklist.push_back(gpsInfo);

    bool accepted = lia.configConstellations(&blacklist);

    // If API rejects immediately, that is PASS for GPS negative test.
    if (!accepted) {
        res.passed = true;
        res.notes = "PASS: GPS blacklist request rejected immediately";
        return res;
    }

    // If accepted, wait briefly for async response.
    for (int i = 0; i < 20 && !gotConfigCb.load(); ++i) {
        usleep(100000); // 100 ms
    }

    if (gotConfigCb.load()) {
        // Accept only not-supported / invalid style responses
        if (cbErr.load() != 0) {
            res.passed = true;
            res.notes = "PASS: GPS blacklist rejected asynchronously, err=" +
                        std::to_string(cbErr.load());
            return res;
        }

        res.notes = "FAIL: GPS blacklist unexpectedly succeeded";
        return res;
    }

    res.notes = "FAIL: GPS blacklist request accepted but no callback received";
    return res;
}

// ---------------------------------------------------------------------------
// VTS-MEAS-001: ADR (Carrier Phase) Validation
// ---------------------------------------------------------------------------
VtsResult test_VTS_MEAS_001() {
    VtsResult res("VTS-MEAS-001", false, "");
    VtsCtx ctx;

    LocationClientApi lca([](LocationCapabilitiesMask caps) {});

    EngineReportCbs reportCbs;
    reportCbs.gnssMeasurementsCallback = [&](const GnssMeasurements& meas) {
        ctx.lastMeas = meas;
        ctx.measReceived = true;
        sem_post(&ctx.sem);
    };

    if (!lca.startPositionSession(100, LOC_REQ_ENGINE_FUSED_BIT, reportCbs, nullptr)) {
        return VtsResult("VTS-MEAS-001", false, "LCA startPositionSession failed");
    }

    // Wait for measurement report
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += 10;
    if (sem_timedwait(&ctx.sem, &ts) == 0) {
        bool adrFound = false;
        int validAdrCount = 0;
        for (const auto& m : ctx.lastMeas.measurements) {
            // Check adrStateMask (not adrState as per platform headers)
            if (m.adrStateMask != 0) {
                adrFound = true;
                validAdrCount++;
            }
        }

        if (adrFound) {
            res.passed = true;
            res.notes = "PASS: Valid ADR data found in " + std::to_string(validAdrCount) + " / " +
                        std::to_string(ctx.lastMeas.measurements.size()) + " measurements";
        } else {
            res.notes = "FAIL: No measurements with valid adrStateMask found";
        }
    } else {
        res.notes = "FAIL: No measurement report received within timeout";
    }

    lca.stopPositionSession();
    return res;
}


// ---------------------------------------------------------------------------
// Main Entry Point
// ---------------------------------------------------------------------------
struct VtsCatalogEntry {
    const char* id;
    const char* api;
    std::function<VtsResult()> run;
};

static const std::vector<VtsCatalogEntry>& getVtsCatalog()
{
    static const std::vector<VtsCatalogEntry> catalog = {
        {"VTS-CONF-001", "GLONASS blacklist", test_VTS_CONF_001},
        {"VTS-CONF-002", "GALILEO blacklist", test_VTS_CONF_002},
        {"VTS-CONF-003", "BEIDOU blacklist", test_VTS_CONF_003},
        {"VTS-CONF-004", "QZSS blacklist", test_VTS_CONF_004},
        {"VTS-CONF-005", "NAVIC blacklist", test_VTS_CONF_005},
        {"VTS-CONF-006", "SBAS blacklist", test_VTS_CONF_006},
        {"VTS-CONF-007", "GPS blacklist negative test",
         test_VTS_CONF_007_GPS_BLACKLIST_NOT_SUPPORTED},
        {"VTS-MEAS-001", "ADR / carrier phase validation", test_VTS_MEAS_001},
    };
    return catalog;
}

void printVtsCatalog()
{
    std::cout << "\nVTS-Equivalent Test Catalog\n";
    std::cout << std::string(78, '-') << "\n";
    std::cout << std::left << std::setw(18) << "TC-ID" << "API / Validation\n";
    std::cout << std::string(78, '-') << "\n";
    for (const auto& test : getVtsCatalog()) {
        std::cout << std::left << std::setw(18) << test.id
                  << test.api << "\n";
    }
}

int runLcaLiaVtsTestSuite(int argc, char** argv) {
    std::cout << "\n>>> Starting LcaLia VTS Test Suite\n";

    std::vector<VtsResult> results;

    // Simple filter logic
    bool runAll = (argc == 0);
    auto shouldRun = [&](const std::string& id) {
        if (runAll) return true;
        for (int i = 0; i < argc; i++) {
            if (argv[i] && id.find(argv[i]) != std::string::npos) {
                return true;
            }
        }
        return false;
    };

    // Catalog is the single source for help, filtering and dispatch.
    for (const auto& test : getVtsCatalog()) {
        if (shouldRun(test.id)) {
            results.push_back(test.run());
        }
    }
    printResults(results);

    // Return 0 if all tests passed
    for (const auto& r : results) {
        if (!r.passed) return 1;
    }
    return 0;
}
