/*
 Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 SPDX-License-Identifier: BSD-3-Clause-Clear
*/

// =============================================================================
// LcaCtsEquivTestSuite.cpp
// Android CTS-Equivalent GNSS Test Suite at LCA/LIA Native Layer
//
// Mapped from: android.location.cts (AOSP CTS ref d1b7eff)
//   GnssTtffTests.java
//   GnssStatusTest.java
//   GnssMeasurementTest.java
//   GnssClockTest.java
//   GnssLocationUpdateIntervalTest.java
//   GnssLocationRateChangeTest.java
//   GnssMeasurementRegistrationTest.java
//   LocationTest.java
//
// =============================================================================

#include <semaphore.h>
#include <unistd.h>
#include <cmath>
#include <chrono>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include <algorithm>
#include <numeric>
#include <functional>
#include <atomic>
#include "LcaCtsEquivTestSuite.h"
#include "LocationClientApi.h"
#include "LocationIntegrationApi.h"

using namespace location_client;
using namespace location_integration;
using namespace std::chrono;

// =============================================================================
// CTS-derived constants
// =============================================================================

// -----------------------------------------------------------------------------
// GnssTtffTests: testTtffWithNetwork / testTtffWithoutNetwork
// -----------------------------------------------------------------------------
static constexpr uint32_t CTS_TTFF_COLD_TIMEOUT_SEC = 90u;   ///< Cold TTFF budget (s)
static constexpr uint32_t CTS_TTFF_HOT_TIMEOUT_SEC  = 30u;   ///< Hot/warm TTFF budget (s)
static constexpr uint32_t CTS_TTFF_SESSION_TIMEOUT_SEC = 120u; ///< Session watchdog (s)

// -----------------------------------------------------------------------------
// GnssStatusTest / SV validation
// -----------------------------------------------------------------------------
static constexpr float CTS_SV_CN0_MIN_DBHZ      = 0.0f;
static constexpr float CTS_SV_CN0_MAX_DBHZ      = 63.0f;
static constexpr float CTS_SV_ELEVATION_MIN_DEG = -90.0f;
static constexpr float CTS_SV_ELEVATION_MAX_DEG = 90.0f;
static constexpr float CTS_SV_AZIMUTH_MIN_DEG   = 0.0f;
static constexpr float CTS_SV_AZIMUTH_MAX_DEG   = 360.0f;
static constexpr uint32_t CTS_SV_MIN_COUNT      = 1u; ///< At least one SV visible

// -----------------------------------------------------------------------------
// LocationTest: location field validity
// -----------------------------------------------------------------------------
static constexpr double CTS_LAT_MIN  = -90.0;
static constexpr double CTS_LAT_MAX  = 90.0;
static constexpr double CTS_LON_MIN  = -180.0;
static constexpr double CTS_LON_MAX  = 180.0;
static constexpr float CTS_HACC_MAX_M = 1000.0f; ///< Horizontal accuracy upper bound (m)
static constexpr float CTS_HACC_MIN_M = 0.0f;

// -----------------------------------------------------------------------------
// GnssLocationUpdateIntervalTest
// -----------------------------------------------------------------------------
static constexpr uint32_t CTS_INTERVAL_TBF_MS = 100u; ///< Requested TBF (ms)
static constexpr uint32_t CTS_INTERVAL_NUM_FIXES = 10u; ///< Number of fixes to collect
static constexpr float CTS_INTERVAL_TOLERANCE_FACTOR = 1.5f;
    ///< Mean TBF <= requested TBF * factor

// -----------------------------------------------------------------------------
// GnssLocationRateChangeTest
// -----------------------------------------------------------------------------
static constexpr uint32_t CTS_RATE_TBF_INITIAL_MS   = 100u;
static constexpr uint32_t CTS_RATE_TBF_FAST_MS      = 500u;
static constexpr uint32_t CTS_RATE_NUM_FIXES_INITIAL = 5u;
static constexpr uint32_t CTS_RATE_NUM_FIXES_FAST    = 5u;

// -----------------------------------------------------------------------------
// GnssMeasurementTest / GnssClockTest
// -----------------------------------------------------------------------------
static constexpr uint32_t CTS_MEAS_TIMEOUT_SEC = 30u;
static constexpr float CTS_MEAS_CN0_MIN_DBHZ   = 0.0f;
static constexpr float CTS_MEAS_CN0_MAX_DBHZ   = 63.0f;
static constexpr double CTS_CLOCK_BIAS_MAX_NS  = 1e9; ///< |biasNs| < 1 second
static constexpr double CTS_CLOCK_DRIFT_MAX_NSPS = 1e6; ///< Drift sanity cap

// -----------------------------------------------------------------------------
// GnssMeasurementRegistrationTest
// -----------------------------------------------------------------------------
static constexpr uint32_t CTS_MEAS_REG_TIMEOUT_SEC = 15u;

// -----------------------------------------------------------------------------
// Cold start: aiding data deletion
// -----------------------------------------------------------------------------
static constexpr uint32_t CTS_DELETE_AIDING_WAIT_MS = 6000u;
    ///< Wait after deleteAllAidingData() (ms)

// -----------------------------------------------------------------------------
// Default session configuration
// -----------------------------------------------------------------------------
static constexpr uint32_t DEFAULT_TBF_MS = 100u;


// =============================================================================
// Internal result struct (mirrors LcaLiaTestSuite pattern)
// =============================================================================

enum class CtsVerdict { PASS, FAIL, SKIP };

struct CtsResult {
    std::string id;
    std::string name;
    CtsVerdict  verdict   = CtsVerdict::FAIL;
    std::string reason;   ///< populated on FAIL/SKIP
    std::string notes;    ///< extra detail (always shown)
};

// =============================================================================
// Helpers
// =============================================================================

static std::string verdictStr(CtsVerdict v) {
    switch (v) {
        case CtsVerdict::PASS: return "PASS";
        case CtsVerdict::FAIL: return "FAIL";
        case CtsVerdict::SKIP: return "SKIP";
    }
    return "UNKNOWN";
}

static std::string svTypeStr(GnssSvType t) {
    switch (t) {
        case GNSS_SV_TYPE_GPS:     return "GPS";
        case GNSS_SV_TYPE_SBAS:    return "SBAS";
        case GNSS_SV_TYPE_GLONASS: return "GLONASS";
        case GNSS_SV_TYPE_QZSS:    return "QZSS";
        case GNSS_SV_TYPE_BEIDOU:  return "BEIDOU";
        case GNSS_SV_TYPE_GALILEO: return "GALILEO";
        case GNSS_SV_TYPE_NAVIC:   return "NAVIC";
        default:                   return "UNKNOWN";
    }
}

// Column widths (W_ID=20 to accommodate long IDs like "CTS-MEAS-CLOCK-001")
static constexpr int W_ID      = 22;
static constexpr int W_NAME    = 42;
static constexpr int W_VERDICT = 7;

static int printResults(const std::vector<CtsResult>& results) {
    std::string sep(W_ID + W_NAME + W_VERDICT + 6, '-');
    std::cout << "\n" << sep << "\n";
    std::cout << std::left
              << std::setw(W_ID)      << "Test ID"
              << std::setw(W_NAME)    << "Test Name"
              << std::setw(W_VERDICT) << "Result"
              << "\n" << sep << "\n";

    uint32_t pass = 0, fail = 0, skip = 0;
    for (const auto& r : results) {
        std::cout << std::left
                  << std::setw(W_ID)      << r.id
                  << std::setw(W_NAME)    << r.name
                  << std::setw(W_VERDICT) << verdictStr(r.verdict)
                  << "\n";
        if (!r.notes.empty())
            std::cout << "  Notes  : " << r.notes << "\n";
        if (!r.reason.empty() && r.verdict != CtsVerdict::PASS)
            std::cout << "  Reason : " << r.reason << "\n";

        switch (r.verdict) {
            case CtsVerdict::PASS: pass++; break;
            case CtsVerdict::FAIL: fail++; break;
            case CtsVerdict::SKIP: skip++; break;
        }
    }
    std::cout << sep << "\n";
    std::cout << "  PASS=" << pass << "  FAIL=" << fail
              << "  SKIP=" << skip
              << "  TOTAL=" << results.size() << "\n";
    std::cout << sep << "\n\n";
    return (fail > 0) ? 1 : 0;
}

static bool prefixMatch(const std::string& id, const std::string& prefix) {
    if (prefix.empty()) return true;
    return id.substr(0, prefix.size()) == prefix;
}

// =============================================================================
// Shared async context
//
// One instance per test, allocated on the stack and passed via pointer.
// =============================================================================
struct GnssCtx {

    // -------------------------------------------------------------------------
    // Outputs populated by callbacks
    // -------------------------------------------------------------------------
    GnssLocation firstLocation{};
    bool gotLocation = false;

    /// Collected locations for multi-fix tests
    std::vector<GnssLocation> locations;

    std::vector<GnssSv> svList;
    bool gotSv = false;

    GnssMeasurements measurements{};
    bool gotMeasurements = false;

    // -------------------------------------------------------------------------
    // Synchronization
    //
    // Separate semaphore per callback type to avoid location/SV/measurement
    // races.
    // -------------------------------------------------------------------------

    /// Posted by the first location callback
    sem_t semLoc{};

    /// Posted when locations.size() >= targetCount
    sem_t semMulti{};

    /// Posted by the first SV callback
    sem_t semSv{};

    /// Posted by the first measurements callback
    sem_t semMeas{};

    // -------------------------------------------------------------------------
    // Configuration
    // -------------------------------------------------------------------------

    /// Number of fixes to collect in multi-fix tests
    uint32_t targetCount = 1u;

    /// Accept only LOC_SESS_SUCCESS fixes when enabled
    bool requireFinalFix = false;
};

// =============================================================================
//  Callback factory helpers
//  We follow the same static-callback + void* cookie pattern used in
//  LcaLiaTestSuite.cpp, adapted to the newer LocReqEngineTypeMask / control
//  flow used in LocationClientApi.
// =============================================================================

static void onGnssLocationCb(const GnssLocation& loc, void* cookie) {
    auto* ctx = static_cast<GnssCtx*>(cookie);

    // When requireFinalFix is set (e.g. cold-start TTFF), only accept a fix
    // that the engine has confirmed as final via LOC_SESS_SUCCESS.
    // Intermediate reports (LOC_SESS_INTERMEDIATE) are silently ignored so
    // that elapsed time and coordinates reflect a genuine final position.
    if (ctx->requireFinalFix && loc.sessionStatus != LOC_SESS_SUCCESS) {
        return;  // ignore – keep waiting for LOC_SESS_SUCCESS
    }

    if (!ctx->gotLocation) {
        ctx->firstLocation = loc;
        ctx->gotLocation   = true;
        sem_post(&ctx->semLoc);
    }
    ctx->locations.push_back(loc);
    if (ctx->locations.size() >= ctx->targetCount)
        sem_post(&ctx->semMulti);
}

static void onGnssSvCb(const std::vector<GnssSv>& svs, void* cookie) {
    auto* ctx = static_cast<GnssCtx*>(cookie);
    if (!ctx->gotSv) {
        ctx->svList = svs;
        ctx->gotSv  = true;
        sem_post(&ctx->semSv);
    }
}

static void onGnssMeasCb(const GnssMeasurements& meas, void* cookie) {
    auto* ctx = static_cast<GnssCtx*>(cookie);
    if (!ctx->gotMeasurements) {
        ctx->measurements    = meas;
        ctx->gotMeasurements = true;
        sem_post(&ctx->semMeas);
    }
}

// Capability / response callbacks (no-op stubs — required by LCA constructor)
static void onCapsCb(LocationCapabilitiesMask /*mask*/) {}
static void onResponseCb(LocationResponse /*resp*/) {}

// =============================================================================
// Helper: create a temporary LCA client, run session, collect data, destroy.
// Returns false if the session timed out without any data.
// =============================================================================

struct SessionConfig {
    uint32_t tbfMs          = DEFAULT_TBF_MS;
    uint32_t timeoutSec     = 30u;
    bool     wantSv         = false;
    bool     wantMeas       = false;
    uint32_t targetCount    = 1u;    ///< how many locations to collect (multi-fix tests)
    bool     requireFinalFix = false; ///< when true: only LOC_SESS_SUCCESS fixes accepted
};

static bool runSession(GnssCtx& ctx, const SessionConfig& cfg) {
    sem_init(&ctx.semLoc,   0, 0);
    sem_init(&ctx.semMulti, 0, 0);
    sem_init(&ctx.semSv,    0, 0);
    sem_init(&ctx.semMeas,  0, 0);
    ctx.targetCount     = cfg.targetCount;
    ctx.requireFinalFix = cfg.requireFinalFix;   // propagate LOC_SESS_SUCCESS filter

    LocationClientApi lca(onCapsCb);

    GnssReportCbs cbs{};
    cbs.gnssLocationCallback = [&ctx](const GnssLocation& loc) {
        onGnssLocationCb(loc, &ctx);
    };
    if (cfg.wantSv) {
        cbs.gnssSvCallback = [&ctx](const std::vector<GnssSv>& svs) {
            onGnssSvCb(svs, &ctx);
        };
    }
    if (cfg.wantMeas) {
        cbs.gnssMeasurementsCallback = [&ctx](const GnssMeasurements& m) {
            onGnssMeasCb(m, &ctx);
        };
    }

    lca.startPositionSession(cfg.tbfMs, cbs, onResponseCb);

    struct timespec ts{};

    // Step 1: Always wait for first location (confirms engine is alive)
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += (long)cfg.timeoutSec;
    sem_timedwait(&ctx.semLoc, &ts);

    // Step 2: Multi-fix collection
    if (cfg.targetCount > 1u) {
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_sec += (long)cfg.timeoutSec;
        sem_timedwait(&ctx.semMulti, &ts);
    }

    // Step 3: Wait for SV data on its own semaphore
    if (cfg.wantSv) {
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_sec += (long)cfg.timeoutSec;
        sem_timedwait(&ctx.semSv, &ts);
    }

    // Step 4: Wait for measurements on its own semaphore
    if (cfg.wantMeas) {
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_sec += (long)cfg.timeoutSec;
        sem_timedwait(&ctx.semMeas, &ts);
    }

    lca.stopPositionSession();
    sem_destroy(&ctx.semLoc);
    sem_destroy(&ctx.semMulti);
    sem_destroy(&ctx.semSv);
    sem_destroy(&ctx.semMeas);

    return ctx.gotLocation || ctx.gotSv || ctx.gotMeasurements;
}

// =============================================================================
//
//  T E S T   I M P L E M E N T A T I O N S
//
// =============================================================================

// -----------------------------------------------------------------------------
// CTS-TTFF-001 : Cold TTFF ≤ 90 s
// GnssTtffTests.java :: testTtffWithoutNetwork
// -----------------------------------------------------------------------------
// =============================================================================
// deleteAllAidingDataAndWait()
// Uses LocationIntegrationApi to issue a full aiding-data wipe and blocks
// until the LocConfigCb confirmation arrives (or timeout).
// Called by test_CTS_TTFF_001 to simulate a true cold start.
// =============================================================================
static bool deleteAllAidingDataAndWait() {
    sem_t semDel;
    sem_init(&semDel, 0, 0);
    bool  cbFired = false;

    // LocConfigCb – fires with CONFIG_AIDING_DATA_DELETION when done
    LocConfigCb configCb = [&](LocConfigTypeEnum cfgType,
                                LocIntegrationResponse /*resp*/) {
        if (cfgType == CONFIG_AIDING_DATA_DELETION) {
            cbFired = true;
            sem_post(&semDel);
        }
    };
    LocConfigPriorityMap priorityMap;   // empty map – default priority for all
    LocIntegrationCbs    intCbs;
    intCbs.configCb = configCb;
    LocationIntegrationApi intApi(priorityMap, intCbs);
    if (!intApi.deleteAllAidingData()) {
        sem_destroy(&semDel);
        return false;
    }

    // Wait for confirmation callback (max CTS_DELETE_AIDING_WAIT_MS)
    struct timespec ts{};
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec  += (long)(CTS_DELETE_AIDING_WAIT_MS / 1000u);
    ts.tv_nsec += (long)((CTS_DELETE_AIDING_WAIT_MS % 1000u) * 1000000L);
    if (ts.tv_nsec >= 1000000000L) {
        ts.tv_sec++;
        ts.tv_nsec -= 1000000000L;
    }
    sem_timedwait(&semDel, &ts);   // ignore ETIMEDOUT – proceed either way
    sem_destroy(&semDel);

    // Extra safety margin so the engine fully settles before session starts
    usleep(500000);  // 500 ms
    return true;
}

static CtsResult test_CTS_TTFF_001() {
    // GnssTtffTests.java :: testTtffColdStart
    // True cold start: wipe all aiding data first, then measure TTFF.
    // CTS threshold: first fix must arrive within CTS_TTFF_COLD_TIMEOUT_SEC.
    CtsResult r;
    r.id   = "CTS-TTFF-001";
    r.name = "Cold TTFF <= 90s";

    std::ostringstream notes;

    // ── Step 1: Delete all aiding data to force a cold start ─────────────────
    printf("[CTS-TTFF-001] Deleting all aiding data for cold start...\n");
    bool deleted = deleteAllAidingDataAndWait();
    if (!deleted) {
        // Non-fatal: proceed but record in notes – engine may still do cold start
        notes << "AidingDeleteFailed=1 | ";
        printf("[CTS-TTFF-001] WARNING: deleteAllAidingData() not confirmed – proceeding\n");
    } else {
        notes << "AidingDeleted=1 | ";
        printf("[CTS-TTFF-001] Aiding data deleted. Starting cold session...\n");
    }

    // ── Step 2: Start position session and measure TTFF ──────────────────────
    GnssCtx ctx{};
    auto startTime = steady_clock::now();

    SessionConfig cfg;
    cfg.tbfMs      = DEFAULT_TBF_MS;
    cfg.timeoutSec      = CTS_TTFF_COLD_TIMEOUT_SEC + 5u;
    cfg.requireFinalFix = true;   // cold start: wait for LOC_SESS_SUCCESS only

    bool got     = runSession(ctx, cfg);
    auto elapsed = duration_cast<seconds>(steady_clock::now() - startTime).count();

    notes << "ElapsedSec=" << elapsed;

    // ── Step 3: Validate ──────────────────────────────────────────────────────
    if (!got || !ctx.gotLocation) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "No valid location fix received within cold start timeout";
    } else if (elapsed == 0) {
        // ElapsedSec=0 means a cached/warm fix was returned immediately.
        // After a full aiding delete, this is invalid for a cold start test.
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "ElapsedSec=0: immediate fix after aiding delete indicates "
                    "warm/cached fix – not a valid cold start";
    } else if (elapsed > static_cast<long>(CTS_TTFF_COLD_TIMEOUT_SEC)) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "Cold TTFF=" + std::to_string(elapsed) +
                    "s exceeds threshold=" +
                    std::to_string(CTS_TTFF_COLD_TIMEOUT_SEC) + "s";
    } else {
        r.verdict = CtsVerdict::PASS;
        notes << " | Lat="    << ctx.firstLocation.latitude
              << " Lon="     << ctx.firstLocation.longitude
              << " HAcc="    << ctx.firstLocation.horizontalAccuracy << "m"
              << " Status=LOC_SESS_SUCCESS";
    }
    r.notes = notes.str();
    return r;
}

// -----------------------------------------------------------------------------
// CTS-TTFF-002 : Hot TTFF ≤ 30 s  (second session after initial fix)
// GnssTtffTests.java :: testTtffHotStart
// -----------------------------------------------------------------------------
static CtsResult test_CTS_TTFF_002() {
    CtsResult r;
    r.id   = "CTS-TTFF-002";
    r.name = "Hot TTFF <= 30s (2nd session)";

    // Warm-up pass
    {
        GnssCtx warm{};
        SessionConfig wCfg;
        wCfg.tbfMs     = DEFAULT_TBF_MS;
        wCfg.timeoutSec = CTS_TTFF_COLD_TIMEOUT_SEC;
        if (!runSession(warm, wCfg)) {
            r.verdict = CtsVerdict::SKIP;
            r.reason  = "Warm-up session failed; cannot evaluate hot TTFF";
            return r;
        }
    }
    sleep(2); // small gap before second session

    GnssCtx ctx{};
    auto start = steady_clock::now();
    SessionConfig cfg;
    cfg.tbfMs      = DEFAULT_TBF_MS;
    cfg.timeoutSec = CTS_TTFF_HOT_TIMEOUT_SEC + 5u;

    bool got = runSession(ctx, cfg);
    auto elapsed = duration_cast<seconds>(steady_clock::now() - start).count();

    std::ostringstream notes;
    notes << "ElapsedSec=" << elapsed;

    if (!got) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "No fix in hot session";
    } else if (elapsed > static_cast<long>(CTS_TTFF_HOT_TIMEOUT_SEC)) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "Hot TTFF=" + std::to_string(elapsed) + "s > " +
                    std::to_string(CTS_TTFF_HOT_TIMEOUT_SEC) + "s";
    } else {
        r.verdict = CtsVerdict::PASS;
        notes << " | HAcc=" << ctx.firstLocation.horizontalAccuracy << "m";
    }
    r.notes = notes.str();
    return r;
}

// -----------------------------------------------------------------------------
// CTS-LOC-001 : Location field validity
// LocationTest.java :: testLocationFieldValidity
// -----------------------------------------------------------------------------
static CtsResult test_CTS_LOC_001() {
    CtsResult r;
    r.id   = "CTS-LOC-001";
    r.name = "Location field validity";

    GnssCtx ctx{};
    SessionConfig cfg;
    cfg.tbfMs      = DEFAULT_TBF_MS;
    cfg.timeoutSec = 30u;

    if (!runSession(ctx, cfg) || !ctx.gotLocation) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "No location fix received";
        return r;
    }

    const auto& loc = ctx.firstLocation;
    std::ostringstream notes;
    notes << "Lat="    << loc.latitude
          << " Lon="   << loc.longitude
          << " HAcc="  << loc.horizontalAccuracy << "m"
          << " Speed=" << loc.speed << "m/s"
          << " Bearing=" << loc.bearing << "deg";
    r.notes = notes.str();

    // Validate each field per CTS LocationTest criteria
    if (loc.latitude  < CTS_LAT_MIN || loc.latitude  > CTS_LAT_MAX) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "latitude=" + std::to_string(loc.latitude) + " out of [-90,90]";
        return r;
    }
    if (loc.longitude < CTS_LON_MIN || loc.longitude > CTS_LON_MAX) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "longitude=" + std::to_string(loc.longitude) + " out of [-180,180]";
        return r;
    }
    if (loc.horizontalAccuracy < CTS_HACC_MIN_M ||
        loc.horizontalAccuracy > CTS_HACC_MAX_M) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "horizontalAccuracy=" +
                    std::to_string(loc.horizontalAccuracy) + "m out of (0,1000]";
        return r;
    }
    if (!(loc.gnssInfoFlags & LCA_GNSS_LOCATION_INFO_ALTITUDE_MEAN_SEA_LEVEL_BIT)) {
        // Not a hard failure in CTS but worth noting
        notes << " | AltBit=ABSENT";
    }
    if (loc.timestamp == 0) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "timestamp is 0";
        return r;
    }
    r.verdict = CtsVerdict::PASS;
    return r;
}

// -----------------------------------------------------------------------------
// CTS-LOC-002 : elapsedRealtime / timestamp monotonically increasing
// LocationTest.java :: testTimestampValidity
// -----------------------------------------------------------------------------
static CtsResult test_CTS_LOC_002() {
    CtsResult r;
    r.id   = "CTS-LOC-002";
    r.name = "Timestamp monotonic across 5 fixes";

    GnssCtx ctx{};
    SessionConfig cfg;
    cfg.tbfMs      = DEFAULT_TBF_MS;
    cfg.timeoutSec   = 30u;
    cfg.targetCount  = 5u;

    runSession(ctx, cfg);

    if (ctx.locations.size() < 2u) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "Collected only " + std::to_string(ctx.locations.size()) +
                    " fixes; need >=2";
        return r;
    }

    bool mono = true;
    for (size_t i = 1; i < ctx.locations.size(); i++) {
        if (ctx.locations[i].timestamp <= ctx.locations[i-1].timestamp) {
            mono = false;
            r.reason = "Timestamp regression at index " + std::to_string(i);
            break;
        }
    }

    std::ostringstream notes;
    notes << "FixesCollected=" << ctx.locations.size();
    if (!ctx.locations.empty())
        notes << " | T0=" << ctx.locations.front().timestamp
              << " Tn=" << ctx.locations.back().timestamp;
    r.notes   = notes.str();
    r.verdict = mono ? CtsVerdict::PASS : CtsVerdict::FAIL;
    return r;
}

// -----------------------------------------------------------------------------
// CTS-SV-001 : SV status – C/N₀ in range [0, 63] dBHz for all visible SVs
// GnssStatusTest.java :: testSvCn0Range
// -----------------------------------------------------------------------------
static CtsResult test_CTS_SV_001() {
    CtsResult r;
    r.id   = "CTS-SV-001";
    r.name = "SV C/N0 in [0,63] dBHz";

    GnssCtx ctx{};
    SessionConfig cfg;
    cfg.tbfMs      = DEFAULT_TBF_MS;
    cfg.timeoutSec = 30u;
    cfg.wantSv     = true;

    runSession(ctx, cfg);

    if (!ctx.gotSv || ctx.svList.empty()) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "No SV report received";
        return r;
    }

    uint32_t badCount = 0;
    std::ostringstream badSvs;
    for (const auto& sv : ctx.svList) {
        if (sv.cN0Dbhz < CTS_SV_CN0_MIN_DBHZ ||
            sv.cN0Dbhz > CTS_SV_CN0_MAX_DBHZ) {
            badCount++;
            badSvs << svTypeStr(sv.type) << "#" << sv.svId
                   << "(cN0=" << sv.cN0Dbhz << ") ";
        }
    }

    std::ostringstream notes;
    notes << "TotalSVs=" << ctx.svList.size()
          << " BadCN0=" << badCount;
    r.notes = notes.str();

    if (badCount > 0) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "Out-of-range C/N0: " + badSvs.str();
    } else {
        r.verdict = CtsVerdict::PASS;
    }
    return r;
}

// -----------------------------------------------------------------------------
// CTS-SV-002 : SV elevation in [-90, +90] degrees
// GnssStatusTest.java :: testSvElevationRange
// -----------------------------------------------------------------------------
static CtsResult test_CTS_SV_002() {
    CtsResult r;
    r.id   = "CTS-SV-002";
    r.name = "SV elevation in [-90,+90] deg";

    GnssCtx ctx{};
    SessionConfig cfg;
    cfg.tbfMs      = DEFAULT_TBF_MS;
    cfg.timeoutSec = 30u;
    cfg.wantSv     = true;

    runSession(ctx, cfg);

    if (!ctx.gotSv || ctx.svList.empty()) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "No SV report received";
        return r;
    }

    uint32_t bad = 0;
    std::ostringstream badSvs;
    for (const auto& sv : ctx.svList) {
        if (sv.elevation < CTS_SV_ELEVATION_MIN_DEG ||
            sv.elevation > CTS_SV_ELEVATION_MAX_DEG) {
            bad++;
            badSvs << svTypeStr(sv.type) << "#" << sv.svId
                   << "(el=" << sv.elevation << ") ";
        }
    }

    std::ostringstream notes;
    notes << "TotalSVs=" << ctx.svList.size() << " BadElev=" << bad;
    r.notes = notes.str();

    r.verdict = (bad == 0) ? CtsVerdict::PASS : CtsVerdict::FAIL;
    if (bad > 0) r.reason = "Bad elevation SVs: " + badSvs.str();
    return r;
}

// -----------------------------------------------------------------------------
// CTS-SV-003 : SV azimuth in [0, 360) degrees
// GnssStatusTest.java :: testSvAzimuthRange
// -----------------------------------------------------------------------------
static CtsResult test_CTS_SV_003() {
    CtsResult r;
    r.id   = "CTS-SV-003";
    r.name = "SV azimuth in [0,360) deg";

    GnssCtx ctx{};
    SessionConfig cfg;
    cfg.tbfMs      = DEFAULT_TBF_MS;
    cfg.timeoutSec = 30u;
    cfg.wantSv     = true;

    runSession(ctx, cfg);

    if (!ctx.gotSv || ctx.svList.empty()) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "No SV report received";
        return r;
    }

    uint32_t bad = 0;
    std::ostringstream badSvs;
    for (const auto& sv : ctx.svList) {
        if (sv.azimuth < CTS_SV_AZIMUTH_MIN_DEG ||
            sv.azimuth >= CTS_SV_AZIMUTH_MAX_DEG) {
            bad++;
            badSvs << svTypeStr(sv.type) << "#" << sv.svId
                   << "(az=" << sv.azimuth << ") ";
        }
    }

    std::ostringstream notes;
    notes << "TotalSVs=" << ctx.svList.size() << " BadAzimuth=" << bad;
    r.notes = notes.str();

    r.verdict = (bad == 0) ? CtsVerdict::PASS : CtsVerdict::FAIL;
    if (bad > 0) r.reason = "Bad azimuth SVs: " + badSvs.str();
    return r;
}

// -----------------------------------------------------------------------------
// CTS-SV-004 : At least one SV visible
// GnssStatusTest.java :: testAtLeastOneSvVisible
// -----------------------------------------------------------------------------
static CtsResult test_CTS_SV_004() {
    CtsResult r;
    r.id   = "CTS-SV-004";
    r.name = "At least one SV visible";

    GnssCtx ctx{};
    SessionConfig cfg;
    cfg.tbfMs      = DEFAULT_TBF_MS;
    cfg.timeoutSec = 30u;
    cfg.wantSv     = true;

    runSession(ctx, cfg);

    std::ostringstream notes;
    notes << "SVCount=" << ctx.svList.size();
    // Break down by constellation
    for (int t = GNSS_SV_TYPE_GPS; t <= GNSS_SV_TYPE_NAVIC; t++) {
        uint32_t cnt = 0;
        for (const auto& sv : ctx.svList)
            if (sv.type == static_cast<GnssSvType>(t)) cnt++;
        if (cnt) notes << " " << svTypeStr(static_cast<GnssSvType>(t)) << "=" << cnt;
    }
    r.notes = notes.str();

    if (!ctx.gotSv || ctx.svList.size() < CTS_SV_MIN_COUNT) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "No SVs visible";
    } else {
        r.verdict = CtsVerdict::PASS;
    }
    return r;
}

// -----------------------------------------------------------------------------
// CTS-SV-005 : SV constellation type must be a known/valid enum value
// GnssStatusTest.java :: testSvConstellationType
// -----------------------------------------------------------------------------
static CtsResult test_CTS_SV_005() {
    CtsResult r;
    r.id   = "CTS-SV-005";
    r.name = "SV constellation type valid";

    GnssCtx ctx{};
    SessionConfig cfg;
    cfg.tbfMs      = DEFAULT_TBF_MS;
    cfg.timeoutSec = 30u;
    cfg.wantSv     = true;

    runSession(ctx, cfg);

    if (!ctx.gotSv || ctx.svList.empty()) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "No SV report received";
        return r;
    }

    uint32_t bad = 0;
    std::ostringstream badSvs;
    for (const auto& sv : ctx.svList) {
        bool valid = (sv.type == GNSS_SV_TYPE_GPS     ||
                      sv.type == GNSS_SV_TYPE_SBAS    ||
                      sv.type == GNSS_SV_TYPE_GLONASS ||
                      sv.type == GNSS_SV_TYPE_QZSS    ||
                      sv.type == GNSS_SV_TYPE_BEIDOU  ||
                      sv.type == GNSS_SV_TYPE_GALILEO ||
                      sv.type == GNSS_SV_TYPE_NAVIC);
        if (!valid) {
            bad++;
            badSvs << "svId=" << sv.svId
                   << "(type=" << static_cast<int>(sv.type) << ") ";
        }
    }

    std::ostringstream notes;
    notes << "TotalSVs=" << ctx.svList.size() << " UnknownType=" << bad;
    r.notes = notes.str();

    r.verdict = (bad == 0) ? CtsVerdict::PASS : CtsVerdict::FAIL;
    if (bad > 0) r.reason = "Unknown SV types: " + badSvs.str();
    return r;
}

// -----------------------------------------------------------------------------
// CTS-INTERVAL-001 : Location update interval accuracy
// GnssLocationUpdateIntervalTest.java :: testGnssUpdateInterval
// Collects N fixes and checks mean inter-fix delta ≤ requestedTBF × tolerance
// -----------------------------------------------------------------------------
static CtsResult test_CTS_INTERVAL_001() {
    CtsResult r;
    r.id   = "CTS-INTERVAL-001";
    r.name = "Location update interval accuracy";

    GnssCtx ctx{};
    SessionConfig cfg;
    cfg.tbfMs        = CTS_INTERVAL_TBF_MS;
    cfg.timeoutSec   = 60u;
    cfg.targetCount  = CTS_INTERVAL_NUM_FIXES;

    runSession(ctx, cfg);

    if (ctx.locations.size() < 2u) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "Only " + std::to_string(ctx.locations.size()) +
                    " fixes collected; need >= 2";
        return r;
    }

    std::vector<double> deltas;
    for (size_t i = 1; i < ctx.locations.size(); i++) {
        double dt = static_cast<double>(
            ctx.locations[i].timestamp - ctx.locations[i-1].timestamp);
        deltas.push_back(dt);
    }
    double mean = std::accumulate(deltas.begin(), deltas.end(), 0.0)
                  / static_cast<double>(deltas.size());
    double threshold = CTS_INTERVAL_TBF_MS * CTS_INTERVAL_TOLERANCE_FACTOR;

    std::ostringstream notes;
    notes << "Fixes="    << ctx.locations.size()
          << " MeanDeltaMs=" << static_cast<int>(mean)
          << " ThresholdMs=" << static_cast<int>(threshold)
          << " ReqTbfMs="    << CTS_INTERVAL_TBF_MS;
    r.notes = notes.str();

    if (mean > threshold) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "MeanDelta=" + std::to_string(static_cast<int>(mean)) +
                    "ms > threshold=" + std::to_string(static_cast<int>(threshold)) + "ms";
    } else {
        r.verdict = CtsVerdict::PASS;
    }
    return r;
}

// -----------------------------------------------------------------------------
// CTS-RATE-001 : Location rate change – switch TBF mid-session
// GnssLocationRateChangeTest.java :: testLocationRateChange
// Phase1: collect at 10 Hz, Phase2: update to 20 Hz, verify faster rate
// -----------------------------------------------------------------------------
static CtsResult test_CTS_RATE_001() {
    CtsResult r;
    r.id   = "CTS-RATE-001";
    r.name = "Location rate change mid-session";

    sem_t sem{};
    sem_init(&sem, 0, 0);

    std::vector<GnssLocation> phase1, phase2;
    bool inPhase2 = false;

    LocationClientApi lca(onCapsCb);

    GnssReportCbs cbs{};
    cbs.gnssLocationCallback = [&](const GnssLocation& loc) {
        if (!inPhase2) {
            phase1.push_back(loc);
            if (phase1.size() >= CTS_RATE_NUM_FIXES_INITIAL)
                sem_post(&sem);
        } else {
            phase2.push_back(loc);
            if (phase2.size() >= CTS_RATE_NUM_FIXES_FAST)
                sem_post(&sem);
        }
    };

    lca.startPositionSession(CTS_RATE_TBF_INITIAL_MS, cbs, onResponseCb);

    // Wait for phase 1
    struct timespec ts{};
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += 30;
    sem_timedwait(&sem, &ts);

    // Switch to fast rate
    inPhase2 = true;
    // updatePositionSession not available on LE.UM.11.3.1 – stop+restart
    lca.stopPositionSession();
    lca.startPositionSession(CTS_RATE_TBF_FAST_MS, cbs, onResponseCb);

    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += 30;
    sem_timedwait(&sem, &ts);

    lca.stopPositionSession();
    sem_destroy(&sem);

    std::ostringstream notes;
    notes << "Phase1Fixes=" << phase1.size()
          << "@" << CTS_RATE_TBF_INITIAL_MS << "ms"
          << " Phase2Fixes=" << phase2.size()
          << "@" << CTS_RATE_TBF_FAST_MS << "ms";

    if (phase2.size() >= 2u) {
        std::vector<double> deltas;
        for (size_t i = 1; i < phase2.size(); i++) {
            deltas.push_back(static_cast<double>(
                phase2[i].timestamp - phase2[i-1].timestamp));
        }
        double mean = std::accumulate(deltas.begin(), deltas.end(), 0.0)
                      / static_cast<double>(deltas.size());
        notes << " Phase2MeanDeltaMs=" << static_cast<int>(mean);
        double threshold = CTS_RATE_TBF_FAST_MS * CTS_INTERVAL_TOLERANCE_FACTOR;
        r.notes = notes.str();

        if (mean > threshold) {
            r.verdict = CtsVerdict::FAIL;
            r.reason  = "Fast-rate mean=" + std::to_string(static_cast<int>(mean)) +
                        "ms > " + std::to_string(static_cast<int>(threshold)) + "ms";
        } else {
            r.verdict = CtsVerdict::PASS;
        }
    } else {
        r.notes   = notes.str();
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "Insufficient phase2 fixes collected";
    }
    return r;
}

// -----------------------------------------------------------------------------
// CTS-MEAS-001 : Measurements received after session start
// GnssMeasurementRegistrationTest.java :: testMeasurementRegistration
// -----------------------------------------------------------------------------
static CtsResult test_CTS_MEAS_001() {
    CtsResult r;
    r.id   = "CTS-MEAS-001";
    r.name = "GNSS measurements received";

    GnssCtx ctx{};
    SessionConfig cfg;
    cfg.tbfMs      = DEFAULT_TBF_MS;
    cfg.timeoutSec = CTS_MEAS_REG_TIMEOUT_SEC;
    cfg.wantMeas   = true;

    runSession(ctx, cfg);

    if (!ctx.gotMeasurements) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "No GnssMeasurements received within " +
                    std::to_string(CTS_MEAS_REG_TIMEOUT_SEC) + "s";
        return r;
    }

    std::ostringstream notes;
    notes << "MeasCount=" << ctx.measurements.measurements.size();
    r.notes   = notes.str();
    r.verdict = CtsVerdict::PASS;
    return r;
}

// -----------------------------------------------------------------------------
// CTS-MEAS-002 : Measurement C/N₀ per-SV in [0, 63] dBHz
// GnssMeasurementTest.java :: testMeasurementCn0Range
// -----------------------------------------------------------------------------
static CtsResult test_CTS_MEAS_002() {
    CtsResult r;
    r.id   = "CTS-MEAS-002";
    r.name = "Measurement C/N0 in [0,63] dBHz";

    GnssCtx ctx{};
    SessionConfig cfg;
    cfg.tbfMs      = DEFAULT_TBF_MS;
    cfg.timeoutSec = CTS_MEAS_TIMEOUT_SEC;
    cfg.wantMeas   = true;

    runSession(ctx, cfg);

    if (!ctx.gotMeasurements || ctx.measurements.measurements.empty()) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "No measurements received";
        return r;
    }

    uint32_t bad = 0;
    std::ostringstream badList;
    for (const auto& m : ctx.measurements.measurements) {
        if (m.carrierToNoiseDbHz < CTS_MEAS_CN0_MIN_DBHZ ||
            m.carrierToNoiseDbHz > CTS_MEAS_CN0_MAX_DBHZ) {
            bad++;
            badList << "svId=" << m.svId
                    << "(cN0=" << m.carrierToNoiseDbHz << ") ";
        }
    }

    std::ostringstream notes;
    notes << "TotalMeas=" << ctx.measurements.measurements.size()
          << " BadCN0=" << bad;
    r.notes = notes.str();

    r.verdict = (bad == 0) ? CtsVerdict::PASS : CtsVerdict::FAIL;
    if (bad > 0) r.reason = "Out-of-range CN0: " + badList.str();
    return r;
}

// -----------------------------------------------------------------------------
// CTS-MEAS-003 : Pseudorange rate uncertainty > 0 for all measurements
// GnssMeasurementTest.java :: testPseudorangeRateUncertainty
// -----------------------------------------------------------------------------
static CtsResult test_CTS_MEAS_003() {
    CtsResult r;
    r.id   = "CTS-MEAS-003";
    r.name = "Pseudorange rate uncertainty > 0";

    GnssCtx ctx{};
    SessionConfig cfg;
    cfg.tbfMs      = DEFAULT_TBF_MS;
    cfg.timeoutSec = CTS_MEAS_TIMEOUT_SEC;
    cfg.wantMeas   = true;

    runSession(ctx, cfg);

    if (!ctx.gotMeasurements || ctx.measurements.measurements.empty()) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "No measurements received";
        return r;
    }

    uint32_t bad = 0;
    for (const auto& m : ctx.measurements.measurements) {
        if (m.pseudorangeRateUncertaintyMps <= 0.0f)
            bad++;
    }

    std::ostringstream notes;
    notes << "TotalMeas=" << ctx.measurements.measurements.size()
          << " ZeroOrNegUncertainty=" << bad;
    r.notes = notes.str();

    r.verdict = (bad == 0) ? CtsVerdict::PASS : CtsVerdict::FAIL;
    if (bad > 0)
        r.reason = std::to_string(bad) +
                   " measurements have pseudorangeRateUncertaintyMps <= 0";
    return r;
}

// -----------------------------------------------------------------------------
// CTS-MEAS-004 : Measurement state flags – at least STATE_CODE_LOCK must be set
//                for tracked SVs
// GnssMeasurementTest.java :: testMeasurementStateBit
// -----------------------------------------------------------------------------
static CtsResult test_CTS_MEAS_004() {
    CtsResult r;
    r.id   = "CTS-MEAS-004";
    r.name = "Meas STATE_CODE_LOCK set for tracked SVs";

    GnssCtx ctx{};
    SessionConfig cfg;
    cfg.tbfMs      = DEFAULT_TBF_MS;
    cfg.timeoutSec = CTS_MEAS_TIMEOUT_SEC;
    cfg.wantMeas   = true;

    runSession(ctx, cfg);

    if (!ctx.gotMeasurements || ctx.measurements.measurements.empty()) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "No measurements received";
        return r;
    }

    // GNSS_MEASUREMENTS_STATE_CODE_LOCK is defined in LocationClientApi.h
    uint32_t bad = 0;
    for (const auto& m : ctx.measurements.measurements) {
        if (!(m.stateMask & GNSS_MEASUREMENTS_STATE_CODE_LOCK_BIT))
            bad++;
    }

    std::ostringstream notes;
    notes << "TotalMeas=" << ctx.measurements.measurements.size()
          << " MissingCodeLock=" << bad;
    r.notes   = notes.str();
    r.verdict = (bad == 0) ? CtsVerdict::PASS : CtsVerdict::FAIL;
    if (bad > 0)
        r.reason = std::to_string(bad) + " measurements missing STATE_CODE_LOCK";
    return r;
}

// -----------------------------------------------------------------------------
// CTS-CLOCK-001 : GNSS Clock – timeNs > 0 and biasUncertaintyNs > 0
// GnssClockTest.java :: testClockFields
// -----------------------------------------------------------------------------
static CtsResult test_CTS_CLOCK_001() {
    CtsResult r;
    r.id   = "CTS-CLOCK-001";
    r.name = "GNSS clock timeNs > 0 & biasUncNs > 0";

    GnssCtx ctx{};
    SessionConfig cfg;
    cfg.tbfMs      = DEFAULT_TBF_MS;
    cfg.timeoutSec = CTS_MEAS_TIMEOUT_SEC;
    cfg.wantMeas   = true;

    runSession(ctx, cfg);

    if (!ctx.gotMeasurements) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "No measurements received";
        return r;
    }

    const auto& clk = ctx.measurements.clock;
    std::ostringstream notes;
    notes << "timeNs="              << clk.timeNs
          << " biasNs="            << clk.biasNs
          << " biasUncNs="         << clk.biasUncertaintyNs
          << " driftNsps="         << clk.driftNsps
          << " driftUncNsps="      << clk.driftUncertaintyNsps
          << " fullBiasNs="        << clk.fullBiasNs;
    r.notes = notes.str();

    if (clk.timeNs <= 0) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "timeNs=" + std::to_string(clk.timeNs) + " is not > 0";
        return r;
    }
    if (clk.biasUncertaintyNs <= 0.0) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "biasUncertaintyNs=" +
                    std::to_string(clk.biasUncertaintyNs) + " is not > 0";
        return r;
    }
    r.verdict = CtsVerdict::PASS;
    return r;
}

// -----------------------------------------------------------------------------
// CTS-CLOCK-002 : GNSS Clock bias within plausible range
// GnssClockTest.java :: testClockBiasRange
// |biasNs| < 1 s and |driftNsps| < 1e6
// -----------------------------------------------------------------------------
static CtsResult test_CTS_CLOCK_002() {
    CtsResult r;
    r.id   = "CTS-CLOCK-002";
    r.name = "GNSS clock bias & drift sanity";

    GnssCtx ctx{};
    SessionConfig cfg;
    cfg.tbfMs      = DEFAULT_TBF_MS;
    cfg.timeoutSec = CTS_MEAS_TIMEOUT_SEC;
    cfg.wantMeas   = true;

    runSession(ctx, cfg);

    if (!ctx.gotMeasurements) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "No measurements received";
        return r;
    }

    const auto& clk = ctx.measurements.clock;
    std::ostringstream notes;
    notes << "biasNs=" << clk.biasNs
          << " driftNsps=" << clk.driftNsps;
    r.notes = notes.str();

    if (std::abs(clk.biasNs) > CTS_CLOCK_BIAS_MAX_NS) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "|biasNs|=" + std::to_string(std::abs(clk.biasNs)) +
                    " > " + std::to_string(static_cast<long long>(CTS_CLOCK_BIAS_MAX_NS));
        return r;
    }
    if (std::abs(clk.driftNsps) > CTS_CLOCK_DRIFT_MAX_NSPS) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "|driftNsps|=" + std::to_string(std::abs(clk.driftNsps)) +
                    " > " + std::to_string(static_cast<long long>(CTS_CLOCK_DRIFT_MAX_NSPS));
        return r;
    }
    r.verdict = CtsVerdict::PASS;
    return r;
}

// -----------------------------------------------------------------------------
// CTS-CLOCK-003 : hwClockDiscontinuityCount does not increment unexpectedly
// GnssClockTest.java :: testHwClockDiscontinuity
// Collects 5 measurement batches and checks discontinuity count is stable
// -----------------------------------------------------------------------------
static CtsResult test_CTS_CLOCK_003() {
    CtsResult r;
    r.id   = "CTS-CLOCK-003";
    r.name = "HW clock discontinuity stable";

    sem_t sem{};
    sem_init(&sem, 0, 0);
    std::vector<int32_t> discCounts;
    constexpr uint32_t TARGET = 5u;

    LocationClientApi lca(onCapsCb);
    GnssReportCbs cbs{};
    cbs.gnssMeasurementsCallback = [&](const GnssMeasurements& m) {
        discCounts.push_back(m.clock.hwClockDiscontinuityCount);
        if (discCounts.size() >= TARGET)
            sem_post(&sem);
    };
    lca.startPositionSession(DEFAULT_TBF_MS, cbs, onResponseCb);

    struct timespec ts{};
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += 30;
    sem_timedwait(&sem, &ts);
    lca.stopPositionSession();
    sem_destroy(&sem);

    if (discCounts.size() < 2u) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "Not enough measurement epochs collected";
        return r;
    }

    bool stable = (discCounts.back() == discCounts.front());
    std::ostringstream notes;
    notes << "Epochs=" << discCounts.size()
          << " DiscFirst=" << discCounts.front()
          << " DiscLast=" << discCounts.back();
    r.notes   = notes.str();
    r.verdict = stable ? CtsVerdict::PASS : CtsVerdict::FAIL;
    if (!stable)
        r.reason = "hwClockDiscontinuityCount changed from " +
                   std::to_string(discCounts.front()) + " to " +
                   std::to_string(discCounts.back());
    return r;
}

// -----------------------------------------------------------------------------
// CTS-MEAS-REG-001 : Measurements stop after stopPositionSession()
// GnssMeasurementRegistrationTest.java :: testMeasurementDeRegistration
// -----------------------------------------------------------------------------
static CtsResult test_CTS_MEAS_REG_001() {
    CtsResult r;
    r.id   = "CTS-MEAS-REG-001";
    r.name = "Measurements stop after session stop";

    sem_t semStart{}, semStop{};
    sem_init(&semStart, 0, 0);
    sem_init(&semStop,  0, 0);

    std::atomic<bool> sessionStopped{false};
    std::atomic<uint32_t> afterStopCount{0};

    LocationClientApi lca(onCapsCb);
    GnssReportCbs cbs{};
    cbs.gnssMeasurementsCallback = [&](const GnssMeasurements& /*m*/) {
        if (!sessionStopped.load()) {
            sem_post(&semStart);
        } else {
            afterStopCount++;
        }
    };

    lca.startPositionSession(DEFAULT_TBF_MS, cbs, onResponseCb);

    // Wait for at least one measurement (confirms session is alive)
    struct timespec ts{};
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += CTS_MEAS_REG_TIMEOUT_SEC;
    int ret = sem_timedwait(&semStart, &ts);
    if (ret != 0) {
        lca.stopPositionSession();
        sem_destroy(&semStart);
        sem_destroy(&semStop);
        r.verdict = CtsVerdict::FAIL;
        r.reason  = "No measurements received before stop";
        return r;
    }

    // Stop the session
    sessionStopped.store(true);
    lca.stopPositionSession();

    // Wait 3 s and check no stray callbacks arrive
    sleep(3);
    sem_destroy(&semStart);
    sem_destroy(&semStop);

    std::ostringstream notes;
    notes << "AfterStopCallbacks=" << afterStopCount.load();
    r.notes = notes.str();

    if (afterStopCount.load() > 0u) {
        r.verdict = CtsVerdict::FAIL;
        r.reason  = std::to_string(afterStopCount.load()) +
                    " measurement callback(s) fired after stopPositionSession()";
    } else {
        r.verdict = CtsVerdict::PASS;
    }
    return r;
}

// =============================================================================
//  E N T R Y   P O I N T
// =============================================================================
struct CtsCatalogEntry {
    const char* id;
    const char* api;
    std::function<CtsResult()> run;
};

static const std::vector<CtsCatalogEntry>& getCtsCatalog()
{
    static const std::vector<CtsCatalogEntry> catalog = {
        {"CTS-TTFF-001", "Cold TTFF <= 90s", test_CTS_TTFF_001},
        {"CTS-TTFF-002", "Hot TTFF <= 30s (2nd session)", test_CTS_TTFF_002},
        {"CTS-LOC-001", "Location field validity", test_CTS_LOC_001},
        {"CTS-LOC-002", "Timestamp monotonic across 5 fixes", test_CTS_LOC_002},
        {"CTS-SV-001", "SV C/N0 in [0,63] dBHz", test_CTS_SV_001},
        {"CTS-SV-002", "SV elevation in [-90,+90] deg", test_CTS_SV_002},
        {"CTS-SV-003", "SV azimuth in [0,360) deg", test_CTS_SV_003},
        {"CTS-SV-004", "At least one SV visible", test_CTS_SV_004},
        {"CTS-SV-005", "SV constellation type valid", test_CTS_SV_005},
        {"CTS-INTERVAL-001", "Location update interval accuracy", test_CTS_INTERVAL_001},
        {"CTS-RATE-001", "Location rate change mid-session", test_CTS_RATE_001},
        {"CTS-MEAS-001", "GNSS measurements received", test_CTS_MEAS_001},
        {"CTS-MEAS-002", "Measurement C/N0 in [0,63] dBHz", test_CTS_MEAS_002},
        {"CTS-MEAS-003", "Pseudorange rate uncertainty > 0", test_CTS_MEAS_003},
        {"CTS-MEAS-004", "STATE_CODE_LOCK set for tracked SVs", test_CTS_MEAS_004},
        {"CTS-CLOCK-001", "GNSS clock fields valid", test_CTS_CLOCK_001},
        {"CTS-CLOCK-002", "GNSS clock bias and drift sanity", test_CTS_CLOCK_002},
        {"CTS-CLOCK-003", "HW clock discontinuity stable", test_CTS_CLOCK_003},
        {"CTS-MEAS-REG-001", "Measurements stop after session stop",
         test_CTS_MEAS_REG_001},
    };
    return catalog;
}

void printCtsCatalog()
{
    std::cout << "\nCTS-Equivalent Test Catalog\n";
    std::cout << std::string(78, '-') << "\n";
    std::cout << std::left << std::setw(22) << "TC-ID" << "API / Validation\n";
    std::cout << std::string(78, '-') << "\n";
    for (const auto& test : getCtsCatalog()) {
        std::cout << std::left << std::setw(22) << test.id
                  << test.api << "\n";
    }
}

int runLcaCtsEquivTestSuite(int argc, char** argv) {

    std::cout << "\n";
    std::cout << "╔══════════════════════════════════════════════════════════╗\n";
    std::cout << "║   LCA CTS-Equivalent GNSS Test Suite                    ║\n";
    std::cout << "║   Mapped from: android.location.cts (AOSP d1b7eff)      ║\n";
    std::cout << "║   Platform   : SA525M / LE Linux (CLIQ-AUTO)            ║\n";
    std::cout << "╚══════════════════════════════════════════════════════════╝\n\n";

    // Build filter list from argv  (mirrors runLcaLiaTestSuite convention)
    // argc==0 / argv==nullptr  →  run all tests
    // argc >0                  →  each argv[i] is a TC-ID prefix to include
    std::vector<std::string> filters;
    for (int i = 0; i < argc; i++) {
        if (argv[i] && argv[i][0] != '\0') {
            filters.emplace_back(argv[i]);
        }
    }

    const auto& dispatch = getCtsCatalog();

    // -----------------------------------------------------------------------
    // Run matching tests
    // -----------------------------------------------------------------------
    std::vector<CtsResult> results;
    results.reserve(dispatch.size());

    for (const auto& e : dispatch) {
        // Filter check – skip if no filter matches this TC-ID
        if (!filters.empty()) {
            bool matched = false;
            for (const auto& f : filters) {
                if (std::string(e.id).rfind(f, 0) == 0) {   // prefix match
                    matched = true;
                    break;
                }
            }
            if (!matched) continue;
        }

        std::cout << "[RUN ] " << e.id << "\n";
        CtsResult res = e.run();
        std::cout << "[" << verdictStr(res.verdict) << "] " << e.id << "\n";
        results.push_back(std::move(res));
    }

    return printResults(results);   // returns 0=all pass, 1=any fail
}
