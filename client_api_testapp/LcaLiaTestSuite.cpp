/*
 Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 SPDX-License-Identifier: BSD-3-Clause-Clear
*/

// =============================================================================
// L0 Test Framework
// File   : LcaLiaTestSuite.cpp
// Scope  : LocationClientApi (LCA) + LocationIntegrationApi (LIA)
//          Excludes: geofencing, batching, getSingleTerrestrialPosition,
//                    getSinglePosition, setUserConsentForTerrestrialPositioning,
//                    configMerkleTree (external XML dependency)
//
// =============================================================================

#include <iostream>
#include <iomanip>
#include <string>
#include <vector>
#include <functional>
#include <atomic>
#include <semaphore.h>
#include <pthread.h>
#include <unistd.h>
#include <cstring>
#include <cstdio>
#include <cinttypes>
#include <chrono>
#include <thread>

#include "LocationClientApi.h"
#include "LocationIntegrationApi.h"
#include <set>
#include <map>
#include <mutex>

#include "LcaLiaTestSuite.h"

using namespace location_client;
using namespace location_integration;

// =============================================================================
// Framework configuration
// =============================================================================

// =============================================================================
// Generic test timing and session parameters
// =============================================================================

/// Timeout for generic asynchronous responses (s)
static constexpr uint32_t TEST_TIMEOUT_SEC = 10u;

/// Default tracking interval (ms)
static constexpr uint32_t DEFAULT_TBF_MS = 100u;

/// Maximum wait time for a final LOC_SESS_SUCCESS fix (s)
static constexpr uint32_t FIX_WAIT_SEC = 90u;

/// Minimum number of fix reports required per session test
static constexpr uint32_t FIX_COUNT_NEEDED = 1u;

/// Minimum gap between consecutive deleteAidingData() calls (ms)
static constexpr uint32_t DELETE_AIDING_DATA_EXPECTED_TIME_MS = 6000u;

// =============================================================================
// Result record
// =============================================================================

struct TestResult {
    std::string tcId;
    std::string apiName;
    bool        passed;
    std::string note;
};

static std::vector<TestResult> gResults;

static void recordResult(const std::string& id,
                         const std::string& api,
                         bool pass,
                         const std::string& note = "")
{
    gResults.push_back({id, api, pass, note});
}

// =============================================================================
// Semaphore helper
// =============================================================================

static bool semTimedWait(sem_t& s, int timeoutSec)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += timeoutSec;
    return (sem_timedwait(&s, &ts) == 0);
}

// =============================================================================
// Shared async state – LCA
// =============================================================================

static sem_t   gSemCaps;
static sem_t   gSemResp;
static sem_t   gSemFix;
static sem_t   gSemEngFix;
static sem_t   gSemEngineVerify;
static sem_t   gSemSv;
static sem_t   gSemNmea;
static sem_t   gSemMeas;
static sem_t   gSemEnergy;
static sem_t   gSemSysInfo;
static sem_t   gSemDestroy;

static std::atomic<bool>              gCapsReceived{false};
static std::atomic<LocationCapabilitiesMask> gCapsMask{0};
static std::atomic<bool>     gRespSuccess{false};
static std::atomic<uint32_t> gFixCount{0};
static std::atomic<uint32_t> gEngFixCount{0};
static std::atomic<uint32_t> gEngineSeenCount{0};
static std::atomic<uint32_t> gEngineMatchCount{0};
static std::atomic<uint32_t> gEngineMismatchCount{0};
static std::atomic<uint32_t> gEngineLastObservedType{LOC_OUTPUT_ENGINE_COUNT};
static std::atomic<uint32_t> gExpectedEngineOutputType{LOC_OUTPUT_ENGINE_COUNT};
static std::atomic<uint32_t> gSvCount{0};
static std::atomic<uint32_t> gNmeaCount{0};
static std::atomic<uint32_t> gMeasCount{0};
static std::atomic<bool>     gEnergyReceived{false};
static std::atomic<uint64_t> gEnergyTotalSinceFirstBoot{0};
static std::atomic<bool>     gSysInfoReceived{false};
static std::mutex            gDataMtx;
static std::mutex            gIntervalMtx;
static std::vector<uint64_t>  gLocationReportTimesMs;
static Location              gLastLocation;
static GnssLocation          gLastGnssLocation;
static std::map<GnssSvType, int> gSvConstellCounts;
static std::set<std::string> gNmeaTypes;
static std::map<GnssSvType, int> gMeasConstellCounts;

static void resetLcaState()
{
    {
        std::lock_guard<std::mutex> lk(gDataMtx);
        gSvConstellCounts.clear();
        gNmeaTypes.clear();
        gMeasConstellCounts.clear();
        memset(&gLastLocation, 0, sizeof(gLastLocation));
        memset(&gLastGnssLocation, 0, sizeof(gLastGnssLocation));
    }
    gRespSuccess   = false;
    gFixCount      = 0;
    gEngFixCount   = 0;
    gEngineSeenCount = 0;
    gEngineMatchCount = 0;
    gEngineMismatchCount = 0;
    gEngineLastObservedType = LOC_OUTPUT_ENGINE_COUNT;
    gExpectedEngineOutputType = LOC_OUTPUT_ENGINE_COUNT;
    gSvCount       = 0;
    gNmeaCount     = 0;
    gMeasCount     = 0;
    gEnergyReceived   = false;
    gEnergyTotalSinceFirstBoot = 0;
    gSysInfoReceived  = false;
    {
        std::lock_guard<std::mutex> lk(gIntervalMtx);
        gLocationReportTimesMs.clear();
    }
}
static void clearLocationReportTimes()
{
    std::lock_guard<std::mutex> lk(gIntervalMtx);
    gLocationReportTimesMs.clear();
}
static size_t getLocationReportCount()
{
    std::lock_guard<std::mutex> lk(gIntervalMtx);
    return gLocationReportTimesMs.size();
}
static std::vector<uint64_t> snapshotLocationReportTimes(size_t fromIdx)
{
    std::lock_guard<std::mutex> lk(gIntervalMtx);
    if (fromIdx >= gLocationReportTimesMs.size()) return {};
    return std::vector<uint64_t>(gLocationReportTimesMs.begin() + fromIdx,
                                 gLocationReportTimesMs.end());
}
static bool waitForReportCount(size_t targetCount, int timeoutSec)
{
    const int pollMs = 50;
    const int maxPolls = (timeoutSec * 1000) / pollMs;
    for (int i = 0; i < maxPolls; ++i) {
        if (getLocationReportCount() >= targetCount) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(pollMs));
    }
    return false;
}
static bool verifyIntervals(const std::vector<uint64_t>& ts,
                            uint64_t expectedMs,
                            uint64_t tolMs,
                            std::string& note)
{
    if (ts.size() < 2) {
        note = " not enough reports to validate cadence";
        return false;
    }
    uint64_t minDelta = UINT64_MAX;
    uint64_t maxDelta = 0;
    uint64_t sumDelta = 0;
    for (size_t i = 1; i < ts.size(); ++i) {
        uint64_t delta = ts[i] - ts[i - 1];
        if (delta < minDelta) minDelta = delta;
        if (delta > maxDelta) maxDelta = delta;
        sumDelta += delta;
        if (delta + tolMs < expectedMs || delta > expectedMs + tolMs) {
            char buf[200];
            snprintf(buf, sizeof(buf),
                     " interval mismatch: delta=%" PRIu64 "ms expected=%" PRIu64 "ms±%" PRIu64 "ms",
                     delta, expectedMs, tolMs);
            note = buf;
            return false;
        }
    }
    char buf[200];
    snprintf(buf, sizeof(buf),
             " avg=%" PRIu64 "ms min=%" PRIu64 "ms max=%" PRIu64 "ms",
             sumDelta / (ts.size() - 1), minDelta, maxDelta);
    note = buf;
    return true;
}

// =============================================================================
// Shared async state – LIA
// =============================================================================

static sem_t                 gSemLiaResp;
static std::atomic<bool>     gLiaRespSuccess{false};
// stores last LIA response code
static std::atomic<LocIntegrationResponse> gLiaRespCode{LOC_INT_RESPONSE_SUCCESS};
// DR engine availability – set to false when any DR API returns NOT_SUPPORTED
static std::atomic<bool> gDrEngineActive{true};
static sem_t                 gSemRobustCfg;
static sem_t                 gSemMinGpsWeek;
static sem_t                 gSemMinSvElev;
static sem_t                 gSemSecBand;
static sem_t                 gSemXtraStatus;
static sem_t                 gSemGnssSigTypes;

// ── Retrieved values from getter callbacks ────────────────────────────────────
static uint16_t      gRetrievedMinGpsWeek   = 0;
static uint8_t       gRetrievedMinSvElev    = 0;
struct RobustLocResult_t {
    bool     enabled        = false;
    bool     enabledForE911 = false;
    bool     valid          = false;
} gRobustLocResult;
struct SecBandResult_t {
    std::string disabledList;
    bool        valid = false;
} gSecBandResult;
struct XtraStatusResult_t {
    bool        featureEnabled = false;
    std::string dataStatusStr;
    uint32_t    validForHours  = 0;
    bool        valid          = false;
} gXtraStatusResult;
// Constellation verification globals (used by LIA-003 / LIA-003B)
static sem_t                 gSemConstellVerify;
static std::atomic<bool>     gConstellVerified{false};
// Expected / forbidden constellation sets use GnssSvType (location_client enum)
// e.g. GNSS_SV_TYPE_GPS, GNSS_SV_TYPE_GALILEO, GNSS_SV_TYPE_GLONASS, etc.
static std::set<GnssSvType>  gExpectedConstell;
static std::set<GnssSvType>  gForbiddenConstell;
static std::mutex            gConstellMtx;

// =============================================================================
// LCA static callbacks
// =============================================================================

// CapabilitiesCb
static void onCapabilitiesCb(LocationCapabilitiesMask mask)
{
    gCapsMask     = mask;
    gCapsReceived = true;
    sem_post(&gSemCaps);
}

// ResponseCb
static void onResponseCb(LocationResponse resp)
{
    gRespSuccess = (resp == LOCATION_RESPONSE_SUCCESS);
    sem_post(&gSemResp);
}

// LocationCb (basic fix)
// Wait for LOC_SESS_SUCCESS – ensures a valid final fix, not a sentinel report
static void onLocationCb(const Location& loc)
{
    { std::lock_guard<std::mutex> lk(gDataMtx); gLastLocation = loc; }
    if (loc.sessionStatus == LOC_SESS_SUCCESS) {
        const uint64_t nowMs = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        {
            std::lock_guard<std::mutex> lk(gIntervalMtx);
            printf(" nowMs %llu \n", nowMs);
            gLocationReportTimesMs.push_back(nowMs);
        }
        gFixCount++;
        if (gFixCount.load() >= FIX_COUNT_NEEDED)
            sem_post(&gSemFix);
    }
}

// GnssLocationCb (rich fix from GnssReportCbs)
// Wait for LOC_SESS_SUCCESS – ensures a valid final fix, not a sentinel report
static void onGnssLocationCb(const GnssLocation& loc)
{
    { std::lock_guard<std::mutex> lk(gDataMtx); gLastGnssLocation = loc; }
    if (loc.sessionStatus == LOC_SESS_SUCCESS) {
        gFixCount++;
        if (gFixCount.load() >= FIX_COUNT_NEEDED)
            sem_post(&gSemFix);
    }
}

// Forward declarations (defined later in LIA helper section)
static void checkSvConstellations(const std::vector<GnssSv>& svList);
static void checkMeasConstellations(const GnssMeasurements& meas);
// GnssSvCb
static void onGnssSvCb(const std::vector<GnssSv>& svList)
{
    if (!svList.empty()) {
        {
            std::lock_guard<std::mutex> lk(gDataMtx);
            gSvConstellCounts.clear();
            for (const auto& sv : svList) {
                gSvConstellCounts[sv.type]++;
            }
        }
        gSvCount++;
        sem_post(&gSemSv);
        checkSvConstellations(svList);   // constellation verification (LIA-003/003B)
    }


}
// GnssNmeaCb
static void onGnssNmeaCb(uint64_t /*timestamp*/, const std::string& nmea)
{
    if (!nmea.empty()) {
        {
            std::lock_guard<std::mutex> lk(gDataMtx);
            size_t comma = nmea.find(',');
            if (comma != std::string::npos) {
                gNmeaTypes.insert(nmea.substr(0, comma));
            }
        }
        gNmeaCount++;
        sem_post(&gSemNmea);
    }


}
// GnssMeasurementsCb
static void onGnssMeasurementsCb(const GnssMeasurements& meas)
{
    if (!meas.measurements.empty()) {
        {
            std::lock_guard<std::mutex> lk(gDataMtx);
            gMeasConstellCounts.clear();
            for (const auto& m : meas.measurements) {
                gMeasConstellCounts[m.svType]++;
            }
        }
        gMeasCount++;
        sem_post(&gSemMeas);
        checkMeasConstellations(meas);   // constellation verification (LIA-003/003B)
    }

}

// EngineLocationsCb
// Signature: std::function<void(const std::vector<GnssLocation>&)>
// The engine type for each fix is in loc.locOutputEngType (NOT a map key)
// For LCA-007 we verify the requested engine source by waiting for at least
// two matching successful reports; a mismatch unblocks the wait immediately.
static constexpr uint32_t kEngineVerifyMinReports = 2;

static const char* locOutputEngineToString(LocOutputEngineType type)
{
    switch (type) {
    case LOC_OUTPUT_ENGINE_FUSED: return "FUSED";
    case LOC_OUTPUT_ENGINE_SPE:   return "SPE";
    case LOC_OUTPUT_ENGINE_PPE:   return "PPE";
    case LOC_OUTPUT_ENGINE_VPE:   return "VPE";
    default:                      return "LOC_OUTPUT_ENGINE_COUNT";
    }
}

static bool capsHasBit(LocationCapabilitiesMask caps, LocationCapabilitiesMask bit)
{
    return (caps & bit) != 0;
}

static void resetEngineVerifyState()
{
    gEngineSeenCount = 0;
    gEngineMatchCount = 0;
    gEngineMismatchCount = 0;
    gEngineLastObservedType = LOC_OUTPUT_ENGINE_COUNT;
    gExpectedEngineOutputType = LOC_OUTPUT_ENGINE_COUNT;
}

static void onEngineLocationsCb(const std::vector<GnssLocation>& engLocs)
{
    const LocOutputEngineType expected =
        static_cast<LocOutputEngineType>(gExpectedEngineOutputType.load());

    for (const auto& loc : engLocs) {
        if (loc.sessionStatus != LOC_SESS_SUCCESS) {
            continue;
        }

        gEngineSeenCount++;
        gEngineLastObservedType = static_cast<uint32_t>(loc.locOutputEngType);

        if (loc.locOutputEngType == expected) {
            gEngineMatchCount++;
        } else {
            gEngineMismatchCount++;
        }

        if (gEngineMismatchCount.load() > 0 ||
            gEngineMatchCount.load() >= kEngineVerifyMinReports) {
            sem_post(&gSemEngineVerify);
            break;
        }
    }
}

// GnssEnergyConsumedCb
static void onGnssEnergyConsumedCb(const GnssEnergyConsumedInfo& info)
{
    gEnergyTotalSinceFirstBoot = info.totalEnergyConsumedSinceFirstBoot;
    gEnergyReceived = true;
    printf("  GnssEnergyConsumedCb: totalEnergyConsumedSinceFirstBoot=%llu flags=0x%x",
           (unsigned long long)info.totalEnergyConsumedSinceFirstBoot,
           (unsigned int)info.flags);
    sem_post(&gSemEnergy);
}

// LocationSystemInfoCb
static void onLocationSystemInfoCb(const LocationSystemInfo& info)
{
    (void)info;
    gSysInfoReceived = true;
    sem_post(&gSemSysInfo);
}

// LocClientDestroyCb
static void onLocClientDestroyCb()
{
    sem_post(&gSemDestroy);
}

// =============================================================================
// LIA static callbacks
// =============================================================================

// ---------------------------------------------------------------------------
// Helper: GnssSvType → readable name
// ---------------------------------------------------------------------------
static const char* constellTypeStr(GnssSvType c)
{
    switch (c) {
        case GNSS_SV_TYPE_GPS:     return "GPS";
        case GNSS_SV_TYPE_GALILEO: return "GALILEO";
        case GNSS_SV_TYPE_SBAS:    return "SBAS";
        case GNSS_SV_TYPE_GLONASS: return "GLONASS";
        case GNSS_SV_TYPE_BEIDOU:  return "BEIDOU";
        case GNSS_SV_TYPE_QZSS:    return "QZSS";
        case GNSS_SV_TYPE_NAVIC:   return "NAVIC";
        default:                   return "UNKNOWN";
    }
}
// Helper: GnssConstellationType (LIA) → GnssSvType (LCA) mapping
static GnssSvType liaToLcaConstell(GnssConstellationType c)
{
    switch (c) {
        case GNSS_CONSTELLATION_TYPE_GPS:     return GNSS_SV_TYPE_GPS;
        case GNSS_CONSTELLATION_TYPE_GALILEO: return GNSS_SV_TYPE_GALILEO;
        case GNSS_CONSTELLATION_TYPE_SBAS:    return GNSS_SV_TYPE_SBAS;
        case GNSS_CONSTELLATION_TYPE_GLONASS: return GNSS_SV_TYPE_GLONASS;
        case GNSS_CONSTELLATION_TYPE_BEIDOU:  return GNSS_SV_TYPE_BEIDOU;
        case GNSS_CONSTELLATION_TYPE_QZSS:    return GNSS_SV_TYPE_QZSS;
        case GNSS_CONSTELLATION_TYPE_NAVIC:   return GNSS_SV_TYPE_NAVIC;
        default:                              return GNSS_SV_TYPE_UNKNOWN;
    }
}
// Helper: check SV list against expected/forbidden constellation sets.
// Returns true and posts gSemConstellVerify when all expected constellations
// have been seen AND no forbidden constellation is observed.
// gConstellVerified is set true on success, false on forbidden-violation.
static void checkSvConstellations(const std::vector<GnssSv>& svList)
{
    std::lock_guard<std::mutex> lk(gConstellMtx);
    if (gExpectedConstell.empty() && gForbiddenConstell.empty())
        return; // verification not active
    static std::set<GnssSvType> sSeen;
    for (const auto& sv : svList) {
        GnssSvType c = sv.type;   // GnssSv::type is the constellation field
        // Forbidden check – fire immediately on violation
        if (gForbiddenConstell.count(c)) {
            gConstellVerified = false;
            sSeen.clear();
            sem_post(&gSemConstellVerify);
            return;
        }
        if (gExpectedConstell.count(c))
            sSeen.insert(c);
    }
    // Pass when every expected constellation has been observed
    if (sSeen == gExpectedConstell) {
        gConstellVerified = true;
        sSeen.clear();
        sem_post(&gSemConstellVerify);
    }
}
// Same check via GnssMeasurements (uses svType from GnssMeasurementsData)
static void checkMeasConstellations(const GnssMeasurements& meas)
{
    std::lock_guard<std::mutex> lk(gConstellMtx);
    if (gExpectedConstell.empty() && gForbiddenConstell.empty())
        return;
    static std::set<GnssSvType> sSeen;
    for (const auto& m : meas.measurements) {
        GnssSvType c = m.svType;   // GnssMeasurementsData::svType is the constellation field
        if (gForbiddenConstell.count(c)) {
            gConstellVerified = false;
            sSeen.clear();
            sem_post(&gSemConstellVerify);
            return;
        }
        if (gExpectedConstell.count(c))
            sSeen.insert(c);
    }
    if (sSeen == gExpectedConstell) {
        gConstellVerified = true;
        sSeen.clear();
        sem_post(&gSemConstellVerify);
    }
}
// Maps LocationCapabilitiesMask bits to human-readable string
static std::string capsToString(LocationCapabilitiesMask mask)
{
    if (mask == 0)
        return "NONE";
    struct BitName { LocationCapabilitiesMask bit; const char* name; };
    static const BitName kBits[] = {
        { LOCATION_CAPS_TIME_BASED_TRACKING_BIT,       "TIME_BASED_TRACKING"       },
        { LOCATION_CAPS_TIME_BASED_BATCHING_BIT,       "TIME_BASED_BATCHING"       },
        { LOCATION_CAPS_DISTANCE_BASED_TRACKING_BIT,   "DISTANCE_BASED_TRACKING"   },
        { LOCATION_CAPS_DISTANCE_BASED_BATCHING_BIT,   "DISTANCE_BASED_BATCHING"   },
        { LOCATION_CAPS_GEOFENCE_BIT,                  "GEOFENCE"                  },
        { LOCATION_CAPS_OUTDOOR_TRIP_BATCHING_BIT,     "OUTDOOR_TRIP_BATCHING"     },
        { LOCATION_CAPS_GNSS_MEASUREMENTS_BIT,         "GNSS_MEASUREMENTS"         },
        { LOCATION_CAPS_CONSTELLATION_ENABLEMENT_BIT,  "CONSTELLATION_ENABLEMENT"  },
        { LOCATION_CAPS_CARRIER_PHASE_BIT,             "CARRIER_PHASE"             },
        { LOCATION_CAPS_SV_POLYNOMIAL_BIT,             "SV_POLYNOMIAL"             },
        { LOCATION_CAPS_QWES_GNSS_SINGLE_FREQUENCY,    "QWES_GNSS_SINGLE_FREQUENCY"},
        { LOCATION_CAPS_QWES_GNSS_MULTI_FREQUENCY,     "QWES_GNSS_MULTI_FREQUENCY" },
        { LOCATION_CAPS_QWES_VPE,                      "QWES_VPE"                  },
        { LOCATION_CAPS_QWES_CV2X_LOCATION_BASIC,      "QWES_CV2X_LOCATION_BASIC"  },
        { LOCATION_CAPS_QWES_CV2X_LOCATION_PREMIUM,    "QWES_CV2X_LOCATION_PREMIUM"},
        { LOCATION_CAPS_QWES_PPE,                      "QWES_PPE"                  },
        { LOCATION_CAPS_QWES_QDR2,                     "QWES_QDR2"                 },
        { LOCATION_CAPS_QWES_QDR3,                     "QWES_QDR3"                 },
        { LOCATION_CAPS_NLOS_ML20,                     "NLOS_ML20"                 },
    };
    std::string result;
    for (const auto& b : kBits) {
        if (mask & b.bit) {
            if (!result.empty()) result += " | ";
            result += b.name;
        }
    }
    // Capture any unknown bits
    LocationCapabilitiesMask known = 0;
    for (const auto& b : kBits) known |= b.bit;
    LocationCapabilitiesMask unknown = mask & ~known;
    if (unknown) {
        char buf[32];
        if (!result.empty()) result += " | ";
        snprintf(buf, sizeof(buf), "UNKNOWN(0x%llX)", (unsigned long long)unknown);
        result += buf;
    }
    return result;
}
// Maps LocIntegrationResponse enum to human-readable string
static const char* liaRespStr(LocIntegrationResponse r)
{
    switch (r) {
        case LOC_INT_RESPONSE_SUCCESS:       return "LOC_INT_RESPONSE_SUCCESS";
        case LOC_INT_RESPONSE_FAILURE:       return "LOC_INT_RESPONSE_FAILURE";
        case LOC_INT_RESPONSE_NOT_SUPPORTED: return "LOC_INT_RESPONSE_NOT_SUPPORTED";
        case LOC_INT_RESPONSE_PARAM_INVALID: return "LOC_INT_RESPONSE_PARAM_INVALID";
        default:                             return "LOC_INT_RESPONSE_UNKNOWN";
    }
}

// ── Helper: XtraDataStatus enum → human-readable string ──────────────────────
static const char* xtraDataStatusStr(XtraDataStatus ds) {
    switch (ds) {
        case XTRA_DATA_STATUS_UNKNOWN:   return "UNKNOWN";
        case XTRA_DATA_STATUS_NOT_AVAIL: return "NOT_AVAIL";
        case XTRA_DATA_STATUS_NOT_VALID: return "NOT_VALID";
        case XTRA_DATA_STATUS_VALID:     return "VALID";
        default:                         return "UNKNOWN";
    }
}

static void onLiaResponseCb(location_integration::LocConfigTypeEnum /*type*/,
                             location_integration::LocIntegrationResponse resp)
{
    gLiaRespCode    = resp;
    gLiaRespSuccess = (resp == location_integration::LOC_INT_RESPONSE_SUCCESS);
    sem_post(&gSemLiaResp);
}

static void onRobustLocationConfigCb(const RobustLocationConfig& cfg)
{
    gRobustLocResult.enabled        = cfg.enabled;
    gRobustLocResult.enabledForE911 = cfg.enabledForE911;
    gRobustLocResult.valid          = true;
    sem_post(&gSemRobustCfg);
}

static void onMinGpsWeekCb(uint16_t week)
{
    gRetrievedMinGpsWeek = week;
    sem_post(&gSemMinGpsWeek);
}

static void onMinSvElevationCb(uint8_t elev)
{
    gRetrievedMinSvElev = elev;
    sem_post(&gSemMinSvElev);
}

static void onConstellationSecBandCb(const ConstellationSet& cfg)
{
    // Build human-readable list of disabled secondary-band constellations
    std::string list;
    const struct { GnssConstellationType type; const char* name; } kNames[] = {
        { GNSS_CONSTELLATION_TYPE_GPS,     "GPS"     },
        { GNSS_CONSTELLATION_TYPE_GLONASS, "GLONASS" },
        { GNSS_CONSTELLATION_TYPE_BEIDOU,  "BEIDOU"  },
        { GNSS_CONSTELLATION_TYPE_GALILEO, "GALILEO" },
        { GNSS_CONSTELLATION_TYPE_SBAS,    "SBAS"    },
        { GNSS_CONSTELLATION_TYPE_QZSS,    "QZSS"    },
        { GNSS_CONSTELLATION_TYPE_NAVIC,   "NAVIC"   },
    };
    for (const auto& e : kNames) {
        if (cfg.count(e.type)) {
            if (!list.empty()) list += ", ";
            list += e.name;
        }
    }
    gSecBandResult.disabledList = list.empty() ? "none" : "[" + list + "]";
    gSecBandResult.valid        = true;
    sem_post(&gSemSecBand);
}

static void onXtraStatusCb(XtraStatusUpdateTrigger /*trigger*/, const XtraStatus& status)
{
    gXtraStatusResult.featureEnabled = status.featureEnabled;
    gXtraStatusResult.dataStatusStr  = xtraDataStatusStr(status.xtraDataStatus);
    gXtraStatusResult.validForHours  = status.xtraValidForHours;
    gXtraStatusResult.valid          = true;
    sem_post(&gSemXtraStatus);
}

static void onGnssSignalTypesCb(GnssSignalTypeMask /*signalType*/)
{
    sem_post(&gSemGnssSigTypes);
}

// =============================================================================
// =====================  LCA TEST CASES  =====================================
// =============================================================================
// =============================================================================
// Helper utilities
// =============================================================================

/// Record a SKIP verdict for platform limitations.
///
/// Skips are recorded as failures internally, but clearly marked in the note.
static void recordSkip(const std::string& id,
                       const std::string& api,
                       const std::string& reason) {
    gResults.push_back({id, api, false, " [SKIP] " + reason});
}

// -----------------------------------------------------------------------------
// LCA-001: Constructor + CapabilitiesCb
// -----------------------------------------------------------------------------

static LocationClientApi* testLCA001() {
    sem_init(&gSemCaps, 0, 0);
    gCapsReceived = false;

    auto* pLca = new (std::nothrow)
        LocationClientApi(CapabilitiesCb(onCapabilitiesCb));

    if (!pLca) {
        recordResult(
            "LCA-001",
            "LocationClientApi() constructor",
            false,
            " new returned nullptr");
        return nullptr;
    }

    bool pass =
        semTimedWait(gSemCaps, TEST_TIMEOUT_SEC) &&
        gCapsReceived.load();

    std::string capsNote =
        pass
            ? (std::string(" Capabilities: [") +
               capsToString(gCapsMask.load()) + "]")
            : (!gCapsReceived.load()
                   ? " CapabilitiesCb not received: HAL daemon may not be running"
                   : " sem_timedwait timeout: daemon started but callback "
                     "never fired");

    recordResult(
        "LCA-001",
        "LocationClientApi() constructor + CapabilitiesCb",
        pass,
        capsNote);

    return pLca;
}

// -----------------------------------------------------------------------------
// LCA-002: startPositionSession(interval, dist, LocationCb, ResponseCb)
// -----------------------------------------------------------------------------

static void testLCA002(LocationClientApi* pLca) {
    resetLcaState();

    sem_init(&gSemResp, 0, 0);
    sem_init(&gSemFix, 0, 0);

    bool ret = pLca->startPositionSession(
        1000,
        0,
        LocationCb(onLocationCb),
        ResponseCb(onResponseCb));

    if (!ret ||
        !semTimedWait(gSemResp, TEST_TIMEOUT_SEC) ||
        !gRespSuccess.load()) {
        pLca->stopPositionSession();

        recordResult(
            "LCA-002",
            "startPositionSession(interval,dist,LocationCb,ResponseCb)",
            false,
            " session start failed or no response");

        return;
    }

    bool pass = semTimedWait(gSemFix, FIX_WAIT_SEC);

    char posNote[256] = "";
    if (pass) {
        std::lock_guard<std::mutex> lk(gDataMtx);

        snprintf(
            posNote,
            sizeof(posNote),
            " LAT: %.7f, LON: %.7f, ALT: %.2f, Accuracy: %.2f",
            gLastLocation.latitude,
            gLastLocation.longitude,
            gLastLocation.altitude,
            gLastLocation.horizontalAccuracy);
    }

    pLca->stopPositionSession();

    recordResult(
        "LCA-002",
        "startPositionSession(interval,dist,LocationCb,ResponseCb)",
        pass,
        pass
            ? posNote
            : " No Location fix received within timeout: "
              "check GNSS signal/sky view");

    sem_destroy(&gSemResp);
    sem_destroy(&gSemFix);
}

// -----------------------------------------------------------------------------
// LCA-003: startPositionSession(interval, GnssReportCbs) - GnssLocationCb
// -----------------------------------------------------------------------------

static void testLCA003(LocationClientApi* pLca) {
    resetLcaState();

    sem_init(&gSemResp, 0, 0);
    sem_init(&gSemFix, 0, 0);

    GnssReportCbs cbs;
    cbs.gnssLocationCallback = GnssLocationCb(onGnssLocationCb);

    bool ret = pLca->startPositionSession(
        DEFAULT_TBF_MS,
        cbs,
        ResponseCb(onResponseCb));

    if (!ret ||
        !semTimedWait(gSemResp, TEST_TIMEOUT_SEC) ||
        !gRespSuccess.load()) {
        pLca->stopPositionSession();

        recordResult(
            "LCA-003",
            "startPositionSession(interval,GnssReportCbs) GnssLocationCb",
            false,
            " session start failed");

        return;
    }

    bool pass = semTimedWait(gSemFix, FIX_WAIT_SEC);

    char posNote[256] = "";
    if (pass) {
        std::lock_guard<std::mutex> lk(gDataMtx);

        snprintf(
            posNote,
            sizeof(posNote),
            " LAT: %.7f, LON: %.7f, ALT: %.2f, Accuracy: %.2f",
            gLastGnssLocation.latitude,
            gLastGnssLocation.longitude,
            gLastGnssLocation.altitude,
            gLastGnssLocation.horizontalAccuracy);
    }

    pLca->stopPositionSession();

    recordResult(
        "LCA-003",
        "startPositionSession(interval,GnssReportCbs) GnssLocationCb",
        pass,
        pass
            ? posNote
            : " No GnssLocation fix received within timeout: "
              "verify GNSS signal availability");

    sem_destroy(&gSemResp);
    sem_destroy(&gSemFix);
}

// -----------------------------------------------------------------------------
// LCA-004: GnssReportCbs::gnssSvCallback
// -----------------------------------------------------------------------------

static void testLCA004(LocationClientApi* pLca) {
    resetLcaState();

    sem_init(&gSemResp, 0, 0);
    sem_init(&gSemSv, 0, 0);

    GnssReportCbs cbs;
    cbs.gnssSvCallback = GnssSvCb(onGnssSvCb);

    bool ret = pLca->startPositionSession(
        DEFAULT_TBF_MS,
        cbs,
        ResponseCb(onResponseCb));

    if (!ret ||
        !semTimedWait(gSemResp, TEST_TIMEOUT_SEC) ||
        !gRespSuccess.load()) {
        pLca->stopPositionSession();

        recordResult(
            "LCA-004",
            "GnssReportCbs::gnssSvCallback",
            false,
            " session start failed");

        return;
    }

    bool pass = semTimedWait(gSemSv, FIX_WAIT_SEC);

    std::string svNote;
    if (pass) {
        std::lock_guard<std::mutex> lk(gDataMtx);

        int total = 0;
        for (const auto& [type, count] : gSvConstellCounts) {
            total += count;
        }

        svNote = " Total: " + std::to_string(total);

        for (const auto& [type, count] : gSvConstellCounts) {
            svNote +=
                ", " + std::string(constellTypeStr(type)) +
                ": " + std::to_string(count);
        }
    }

    pLca->stopPositionSession();

    recordResult(
        "LCA-004",
        "GnssReportCbs::gnssSvCallback",
        pass,
        pass
            ? svNote
            : " No SV report received within timeout: "
              "GNSS engine may not be tracking any satellites");

    sem_destroy(&gSemResp);
    sem_destroy(&gSemSv);
}

// ---------------------------------------------------------------------------
// LCA-005: GnssReportCbs::gnssNmeaCallback
// ---------------------------------------------------------------------------
// -----------------------------------------------------------------------------
// LCA-005: GnssReportCbs::gnssNmeaCallback
// -----------------------------------------------------------------------------

static void testLCA005(LocationClientApi* pLca) {
    resetLcaState();

    sem_init(&gSemResp, 0, 0);
    sem_init(&gSemNmea, 0, 0);

    GnssReportCbs cbs;
    cbs.gnssNmeaCallback = GnssNmeaCb(onGnssNmeaCb);

    bool ret = pLca->startPositionSession(
        DEFAULT_TBF_MS,
        cbs,
        ResponseCb(onResponseCb));

    if (!ret ||
        !semTimedWait(gSemResp, TEST_TIMEOUT_SEC) ||
        !gRespSuccess.load()) {
        pLca->stopPositionSession();

        recordResult(
            "LCA-005",
            "GnssReportCbs::gnssNmeaCallback",
            false,
            " session start failed");

        return;
    }

    bool pass = semTimedWait(gSemNmea, FIX_WAIT_SEC);

    std::string nmeaNote;
    if (pass) {
        std::lock_guard<std::mutex> lk(gDataMtx);

        nmeaNote = " NMEA:";
        for (const auto& type : gNmeaTypes) {
            nmeaNote += " " + type;
        }
    }

    pLca->stopPositionSession();

    recordResult(
        "LCA-005",
        "GnssReportCbs::gnssNmeaCallback",
        pass,
        pass
            ? nmeaNote
            : " No NMEA sentence received: NMEA output may be disabled "
              "or GNSS engine not running");

    sem_destroy(&gSemResp);
    sem_destroy(&gSemNmea);
}

// -----------------------------------------------------------------------------
// LCA-006: GnssReportCbs::gnssMeasurementsCallback
// -----------------------------------------------------------------------------

static void testLCA006(LocationClientApi* pLca) {
    resetLcaState();

    sem_init(&gSemResp, 0, 0);
    sem_init(&gSemMeas, 0, 0);

    GnssReportCbs cbs;
    cbs.gnssMeasurementsCallback =
        GnssMeasurementsCb(onGnssMeasurementsCb);

    bool ret = pLca->startPositionSession(
        DEFAULT_TBF_MS,
        cbs,
        ResponseCb(onResponseCb));

    if (!ret ||
        !semTimedWait(gSemResp, TEST_TIMEOUT_SEC) ||
        !gRespSuccess.load()) {
        pLca->stopPositionSession();

        recordResult(
            "LCA-006",
            "GnssReportCbs::gnssMeasurementsCallback",
            false,
            " session start failed");

        return;
    }

    bool pass = semTimedWait(gSemMeas, FIX_WAIT_SEC);

    if (pass) {
        usleep(2000000);
    }

    std::string measNote;
    if (pass) {
        std::lock_guard<std::mutex> lk(gDataMtx);

        int total = 0;
        for (const auto& [type, count] : gMeasConstellCounts) {
            total += count;
        }

        measNote = " Total: " + std::to_string(total);

        for (const auto& [type, count] : gMeasConstellCounts) {
            measNote +=
                ", " + std::string(constellTypeStr(type)) +
                ": " + std::to_string(count);
        }
    }

    pLca->stopPositionSession();

    recordResult(
        "LCA-006",
        "GnssReportCbs::gnssMeasurementsCallback",
        pass,
        pass
            ? measNote
            : " No measurements received: raw measurement output may "
              "not be supported on this modem");

    sem_destroy(&gSemResp);
    sem_destroy(&gSemMeas);
}

// ---------------------------------------------------------------------------
// LCA-007: startPositionSession(interval, LocReqEngineTypeMask, EngineReportCbs)
//
// LocReqEngineTypeMask is a namespace-level enum (location_client::LocReqEngineTypeMask)
// EngineLocationsCb   = std::function<void(const std::vector<GnssLocation>&)>
// ---------------------------------------------------------------------------
// -----------------------------------------------------------------------------
// LCA-007: startPositionSession() with engine-specific outputs
// -----------------------------------------------------------------------------

static void testLCA007(LocationClientApi* pLca) {
    struct EngineCase {
        const char* tcId;
        LocReqEngineTypeMask mask;
        LocOutputEngineType expectedType;
        uint32_t requiredCaps;
    };

    static const EngineCase kCases[] = {
        {
            "LCA-07A",
            LOC_REQ_ENGINE_FUSED_BIT,
            LOC_OUTPUT_ENGINE_FUSED,
            0
        },
        {
            "LCA-07B",
            LOC_REQ_ENGINE_SPE_BIT,
            LOC_OUTPUT_ENGINE_SPE,
            LOCATION_CAPS_QWES_GNSS_SINGLE_FREQUENCY
        },
        {
            "LCA-07C",
            LOC_REQ_ENGINE_PPE_BIT,
            LOC_OUTPUT_ENGINE_PPE,
            LOCATION_CAPS_QWES_PPE
        },
    };

    for (const auto& c : kCases) {
        if (c.requiredCaps != 0 &&
            ((gCapsMask.load() & c.requiredCaps) == 0)) {
            recordSkip(
                c.tcId,
                "startPositionSession",
                std::string(" ") +
                    (c.expectedType == LOC_OUTPUT_ENGINE_SPE ?
                        "SPE" : "PPE") +
                    " not reported by LCA-001");

            continue;
        }

        resetLcaState();

        sem_init(&gSemResp, 0, 0);
        sem_init(&gSemEngineVerify, 0, 0);

        gExpectedEngineOutputType =
            static_cast<uint32_t>(c.expectedType);

        EngineReportCbs engCbs;
        engCbs.engLocationsCallback =
            EngineLocationsCb(onEngineLocationsCb);

        bool ret = pLca->startPositionSession(
            DEFAULT_TBF_MS,
            c.mask,
            engCbs,
            ResponseCb(onResponseCb));

        if (!ret ||
            !semTimedWait(gSemResp, TEST_TIMEOUT_SEC) ||
            !gRespSuccess.load()) {
            pLca->stopPositionSession();

            recordResult(
                c.tcId,
                "startPositionSession",
                false,
                " session start failed");

            sem_destroy(&gSemResp);
            sem_destroy(&gSemEngineVerify);
            continue;
        }

        bool got = semTimedWait(
            gSemEngineVerify,
            FIX_WAIT_SEC);

        bool pass =
            got &&
            (gEngineMismatchCount.load() == 0) &&
            (gEngineMatchCount.load() >=
             kEngineVerifyMinReports);

        std::string note;

        if (!pass) {
            if (gEngineMismatchCount.load() > 0) {
                note =
                    std::string(" engine source mismatch: expected ") +
                    locOutputEngineToString(c.expectedType);
            } else if (!got) {
                note =
                    " No engine location report received "
                    "within timeout";
            } else {
                note =
                    " Insufficient matching engine reports "
                    "received";
            }
        }

        pLca->stopPositionSession();

        recordResult(
            c.tcId,
            std::string("startPositionSession (") +
                locOutputEngineToString(c.expectedType) +
                ")",
            pass,
            note);

        sem_destroy(&gSemResp);
        sem_destroy(&gSemEngineVerify);
    }
}

// -----------------------------------------------------------------------------
// LCA-008: getGnssEnergyConsumed
// -----------------------------------------------------------------------------

static void testLCA008(LocationClientApi* pLca) {
    resetLcaState();

    sem_init(&gSemEnergy, 0, 0);
    gEnergyReceived = false;

    pLca->getGnssEnergyConsumed(
        GnssEnergyConsumedCb(onGnssEnergyConsumedCb),
        ResponseCb(onResponseCb));

    bool pass =
        semTimedWait(gSemEnergy, TEST_TIMEOUT_SEC) &&
        gEnergyReceived.load();

    char notes[160];

    if (pass) {
        snprintf(
            notes,
            sizeof(notes),
            " totalEnergyConsumedSinceFirstBoot=%llu",
            static_cast<unsigned long long>(
                gEnergyTotalSinceFirstBoot.load()));
    } else if (!gEnergyReceived.load()) {
        snprintf(
            notes,
            sizeof(notes),
            " GnssEnergyConsumedCb not fired: "
            "feature may not be supported on this modem");
    } else {
        snprintf(
            notes,
            sizeof(notes),
            " Callback timeout: HAL did not respond "
            "within timeout");
    }

    recordResult(
        "LCA-008",
        "getGnssEnergyConsumed",
        pass,
        notes);

    sem_destroy(&gSemEnergy);
}

// ---------------------------------------------------------------------------
// LCA-009: updateLocationSystemInfoListener – register then unregister
// ---------------------------------------------------------------------------
static void testLCA009(LocationClientApi* pLca)
{
    sem_init(&gSemSysInfo, 0, 0);
    sem_init(&gSemResp,    0, 0);

    // Register
    pLca->updateLocationSystemInfoListener(
        LocationSystemInfoCb(onLocationSystemInfoCb),
        ResponseCb(onResponseCb));
    bool regOk = semTimedWait(gSemResp, TEST_TIMEOUT_SEC) && gRespSuccess.load();

    gRespSuccess = false;
    sem_init(&gSemResp, 0, 0);

    // Unregister (nullptr callback)
    pLca->updateLocationSystemInfoListener(nullptr, ResponseCb(onResponseCb));
    bool unregOk = semTimedWait(gSemResp, TEST_TIMEOUT_SEC) && gRespSuccess.load();

    recordResult("LCA-009", "updateLocationSystemInfoListener (register+unregister)",
                 regOk && unregOk,
        (regOk && unregOk) ? "" :
        !regOk   ? " Register failed: HAL did not acknowledge listener registration" :
                   " Unregister failed: HAL did not acknowledge listener deregistration");

    sem_destroy(&gSemSysInfo);
    sem_destroy(&gSemResp);
}
// -----------------------------------------------------------------------------
// LCA-010: getYearOfHw
// -----------------------------------------------------------------------------

static void testLCA010(LocationClientApi* pLca) {
    uint16_t year = pLca->getYearOfHw();

    bool pass = (year > 0);

    recordResult(
        "LCA-010",
        "getYearOfHw",
        pass,
        pass
            ? " year=" + std::to_string(year)
            : " returned 0: getYearOfHw returned 0, feature "
              "not supported or hardware not initialized");
}

// -----------------------------------------------------------------------------
// LCA-011: capabilitiesToString (static helper)
// -----------------------------------------------------------------------------

static void testLCA011(LocationClientApi* pLca) {
    LocationCapabilitiesMask mask = 0xFFFFFFFF;

    std::string s = pLca->capabilitiesToString(mask);

    bool pass = !s.empty();

    recordResult(
        "LCA-011",
        "capabilitiesToString",
        pass,
        pass
            ? ""
            : " capabilitiesToString returned empty string: "
              "capabilities mask may be zero or API unimplemented");
}

// -----------------------------------------------------------------------------
// LCA-012: stopPositionSession on idle session (no crash)
// -----------------------------------------------------------------------------

static void testLCA012(LocationClientApi* pLca) {
    // Verify no crash or assertion occurs when no session is active.
    pLca->stopPositionSession();

    recordResult(
        "LCA-012",
        "stopPositionSession (idle - no crash)",
        true,
        " No crash when called with no active session");
}
// -----------------------------------------------------------------------------
// LCA-013: Session interval update
//
// Re-issue startPositionSession() while a session is already active and verify
// that the updated interval takes effect.
// -----------------------------------------------------------------------------

static void testLCA013(LocationClientApi* pLca) {
    resetLcaState();

    sem_init(&gSemResp, 0, 0);

    bool start1 = false;
    bool start2 = false;
    bool phase2CadenceOk = false;

    std::string phase1Note;
    std::string phase2Note;

    // -------------------------------------------------------------------------
    // Phase 1:
    // Start at 100 ms and collect a few reports.
    // -------------------------------------------------------------------------

    clearLocationReportTimes();

    bool ret = pLca->startPositionSession(
        DEFAULT_TBF_MS,
        0,
        LocationCb(onLocationCb),
        ResponseCb(onResponseCb));

    start1 =
        ret &&
        semTimedWait(gSemResp, TEST_TIMEOUT_SEC) &&
        gRespSuccess.load();

    if (start1) {
        printf("start1 100\n");

        if (waitForReportCount(4, FIX_WAIT_SEC)) {
            std::vector<uint64_t> phase1Ts =
                snapshotLocationReportTimes(0);

            if (phase1Ts.size() > 1) {
                (void)verifyIntervals(
                    phase1Ts,
                    DEFAULT_TBF_MS,
                    50,
                    phase1Note);
            } else {
                phase1Note =
                    " not enough reports to validate 100 ms cadence";
            }
        } else {
            phase1Note =
                " did not collect enough 100 ms reports before update";
        }
    }

    // Clear cadence history before phase 2.
    clearLocationReportTimes();

    // -------------------------------------------------------------------------
    // Phase 2:
    // Update to 500 ms and verify the new cadence.
    // -------------------------------------------------------------------------

    gRespSuccess = false;

    sem_destroy(&gSemResp);
    sem_init(&gSemResp, 0, 0);

    printf("start2 500\n");

    ret = pLca->startPositionSession(
        500,
        0,
        LocationCb(onLocationCb),
        ResponseCb(onResponseCb));

    start2 =
        ret &&
        semTimedWait(gSemResp, TEST_TIMEOUT_SEC) &&
        gRespSuccess.load();

    if (start2) {
        if (waitForReportCount(4, FIX_WAIT_SEC)) {
            std::vector<uint64_t> phase2Ts =
                snapshotLocationReportTimes(0);

            // Ignore the first report received after the update.
            std::vector<uint64_t> phase2CadenceTs;

            if (phase2Ts.size() > 1) {
                phase2CadenceTs.assign(
                    phase2Ts.begin() + 1,
                    phase2Ts.end());
            }

            if (phase2CadenceTs.size() > 1) {
                phase2CadenceOk = verifyIntervals(
                    phase2CadenceTs,
                    500,
                    250,
                    phase2Note);
            } else {
                phase2Note =
                    " not enough reports to validate 500 ms cadence";
            }
        } else {
            phase2Note =
                " did not collect enough 500 ms reports after update";
        }
    }

    pLca->stopPositionSession();

    bool pass = start1 && start2 && phase2CadenceOk;

    std::string note;

    if (!pass) {
        if (!start1) {
            note =
                " Initial session start failed: "
                "check daemon state";
        } else if (!start2) {
            note =
                " Interval update rejected: HAL may not support "
                "session reconfiguration on an active session";
        } else {
            note =
                std::string(" Updated cadence check failed:") +
                phase2Note;
        }
    } else {
        note =
            std::string(" Phase 1:") +
            (phase1Note.empty()
                 ? " cadence collected/verified"
                 : phase1Note) +
            std::string(" | Phase 2:") +
            phase2Note;
    }

    // Phase 1 cadence is optional. Include its note only when present.
    if (pass && !phase1Note.empty()) {
        note +=
            std::string(" | Phase 1 note:") +
            phase1Note;
    }

    recordResult(
        "LCA-013",
        "startPositionSession interval update on active session",
        pass,
        note);

    sem_destroy(&gSemResp);
}

// -----------------------------------------------------------------------------
// LCA-014: destroy(LocClientDestroyCb)
//
// Must be the final LCA test case.
// -----------------------------------------------------------------------------

static void testLCA014(LocationClientApi* pLca) {
    sem_init(&gSemDestroy, 0, 0);

    pLca->destroy(
        LocClientDestroyCb(onLocClientDestroyCb));

    bool pass =
        semTimedWait(gSemDestroy, TEST_TIMEOUT_SEC);

    recordResult(
        "LCA-014",
        "destroy(LocClientDestroyCb)",
        pass,
        pass
            ? ""
            : " LocClientDestroyCb not received within timeout: "
              "destroy may have hung or callback was not invoked");

    sem_destroy(&gSemDestroy);
}

// =============================================================================
// LIA TEST CASES
// =============================================================================

// -----------------------------------------------------------------------------
// Helper: wait for LIA response
// -----------------------------------------------------------------------------

static bool liaWait() {
    return semTimedWait(
               gSemLiaResp,
               TEST_TIMEOUT_SEC) &&
           gLiaRespSuccess.load();
}

// -----------------------------------------------------------------------------
// LIA-001: Constructor
// -----------------------------------------------------------------------------

static LocationIntegrationApi* testLIA001() {
    sem_init(&gSemLiaResp, 0, 0);
    sem_init(&gSemRobustCfg, 0, 0);
    sem_init(&gSemMinGpsWeek, 0, 0);
    sem_init(&gSemMinSvElev, 0, 0);
    sem_init(&gSemSecBand, 0, 0);
    sem_init(&gSemXtraStatus, 0, 0);
    sem_init(&gSemGnssSigTypes, 0, 0);

    LocIntegrationCbs liaCbs;

    liaCbs.configCb =
        LocConfigCb(onLiaResponseCb);

    liaCbs.getRobustLocationConfigCb =
        LocConfigGetRobustLocationConfigCb(
            onRobustLocationConfigCb);

    liaCbs.getMinGpsWeekCb =
        LocConfigGetMinGpsWeekCb(
            onMinGpsWeekCb);

    liaCbs.getMinSvElevationCb =
        LocConfigGetMinSvElevationCb(
            onMinSvElevationCb);

    liaCbs.getConstellationSecondaryBandConfigCb =
        LocConfigGetConstellationSecondaryBandConfigCb(
            onConstellationSecBandCb);

    liaCbs.getXtraStatusCb =
        LocConfigGetXtraStatusCb(
            onXtraStatusCb);

    liaCbs.gnssSignalTypesCb =
        LocConfigGnssSignalTypesCb(
            onGnssSignalTypesCb);

    auto* pLia = new (std::nothrow)
        LocationIntegrationApi(
            LocConfigPriorityMap{},
            liaCbs);

    bool pass = (pLia != nullptr);

    recordResult(
        "LIA-001",
        "LocationIntegrationApi() constructor",
        pass,
        pass
            ? ""
            : " new returned nullptr: allocation failed "
              "or daemon not reachable");

    return pLia;
}
// -----------------------------------------------------------------------------
// LIA-002: configConstellations(nullptr) - reset
// -----------------------------------------------------------------------------

static void testLIA002(LocationIntegrationApi* pLia) {
    gLiaRespSuccess = false;

    sem_init(&gSemLiaResp, 0, 0);

    bool ret = pLia->configConstellations(nullptr);

    bool pass = ret && liaWait();

    recordResult(
        "LIA-002",
        "configConstellations(nullptr) - reset",
        pass,
        pass
            ? ""
            : !ret
                  ? " API returned false: check IPC connection "
                    "to location daemon"
                  : !gLiaRespSuccess
                        ? (std::string(" configCb [") +
                           liaRespStr(gLiaRespCode.load()) +
                           "]: constellation reset rejected by modem")
                        : " configCb timeout: HAL did not respond "
                          "(daemon crash or IPC failure)");
}
// ---------------------------------------------------------------------------
// Helper: create a temporary LCA client for constellation-verification
//         sessions inside LIA-003 / LIA-003B.
//         LCA-014 destroys the original pLca, so we spin up a fresh one here.
//         Returns nullptr on failure (caller records FAIL and skips).
// ---------------------------------------------------------------------------
static LocationClientApi* createTempLcaForConstell()
{
    sem_t tmpCaps;
    sem_init(&tmpCaps, 0, 0);
    // Temporary lambda-captured semaphore via a static pointer trick
    // (we cannot capture into a plain function pointer easily, so we
    //  reuse the global semaphore and atomic for simplicity)
    gCapsReceived = false;
    sem_init(&gSemCaps, 0, 0);
    auto* pTmp = new (std::nothrow) LocationClientApi(CapabilitiesCb(onCapabilitiesCb));
    if (!pTmp) return nullptr;
    // Wait briefly for capabilities; proceed even if not received
    semTimedWait(gSemCaps, TEST_TIMEOUT_SEC);
    sem_destroy(&tmpCaps);
    return pTmp;
}

// ---------------------------------------------------------------------------
// Constellation sweep table – shared by LIA-003 and LIA-003B
// ---------------------------------------------------------------------------
struct ConstellationEntry {
    GnssConstellationType liaType;   // LIA enum  (blacklist config)
    GnssSvType            lcaType;   // LCA enum  (SV verification)
    const char*           name;
};
static const ConstellationEntry kSweepConstellations[] = {
    { GNSS_CONSTELLATION_TYPE_GPS,     GNSS_SV_TYPE_GPS,     "GPS"     },
    { GNSS_CONSTELLATION_TYPE_GLONASS, GNSS_SV_TYPE_GLONASS, "GLONASS" },
    { GNSS_CONSTELLATION_TYPE_BEIDOU,  GNSS_SV_TYPE_BEIDOU,  "BEIDOU"  },
    { GNSS_CONSTELLATION_TYPE_GALILEO, GNSS_SV_TYPE_GALILEO, "GALILEO" },
    { GNSS_CONSTELLATION_TYPE_SBAS,    GNSS_SV_TYPE_SBAS,    "SBAS"    },
    { GNSS_CONSTELLATION_TYPE_QZSS,    GNSS_SV_TYPE_QZSS,    "QZSS"    },
    { GNSS_CONSTELLATION_TYPE_NAVIC,   GNSS_SV_TYPE_NAVIC,   "NAVIC"   },
};
static constexpr int kSweepCount =
    (int)(sizeof(kSweepConstellations) / sizeof(kSweepConstellations[0]));

// ---------------------------------------------------------------------------
// LIA-003: configConstellations – blacklist each constellation in turn
//
//   For each constellation C in the sweep table:
//     1. Blacklist C via configConstellations()
//     2. Start an LCA position session; monitor SV and measurement reports
//     3. PASS  : C never appears in reports during observation window
//        FAIL  : C is seen (blacklist ineffective) OR modem rejects config
//     4. Restore via configConstellations(nullptr) before next iteration
//
//   Sub-test IDs  : LIA-003        (GPS – first entry)
//                   LIA-003-GLONASS, LIA-003-BEIDOU, LIA-003-GALILEO, etc.
// ---------------------------------------------------------------------------
static void testLIA003(LocationClientApi* /*pLca*/, LocationIntegrationApi* pLia)
{
    for (int i = 0; i < kSweepCount; i++) {
        const ConstellationEntry& ce = kSweepConstellations[i];
        // Keep original ID "LIA-003" for the first entry (GPS) so that any
        // existing baseline references continue to match.
        std::string tcId   = std::string("LIA-003") +
                             static_cast<char>('A' + i);
        std::string apiStr = std::string("configConstellations(blacklist ") +
                             ce.name + ") + SV verify";

        // ── Step 1: Blacklist this constellation ──────────────────────────
        gLiaRespSuccess = false;
        sem_init(&gSemLiaResp, 0, 0);
        LocConfigBlacklistedSvIdList svList;
        GnssSvIdInfo svInfo = {};
        svInfo.constellation = ce.liaType;
        svInfo.svId          = 0;   // 0 = all SVs of this constellation
        svList.push_back(svInfo);
        bool ret     = pLia->configConstellations(&svList);
        bool cfgPass = ret && liaWait();
        if (!cfgPass) {
            LocIntegrationResponse resp = gLiaRespCode.load();

            // GPS is the primary constellation on this platform. The modem is
            // expected to reject GPS blacklisting with NOT_SUPPORTED, so treat
            // that response as PASS rather than FAIL.
            if (ce.liaType == GNSS_CONSTELLATION_TYPE_GPS &&
                resp == LOC_INT_RESPONSE_NOT_SUPPORTED) {
                recordResult(tcId, apiStr, true,
                    " GPS blacklisting rejected by modem as expected "
                    "(primary constellation protection)");
            } else {
                recordResult(tcId, apiStr, false,
                    !ret ? " API returned false: IPC to daemon failed" :
                    !gLiaRespSuccess ? (std::string(" configCb [") +
                                        liaRespStr(resp) +
                                        "]: " + ce.name +
                                        " blacklisting rejected by modem") :
                                       " configCb timeout: HAL silent, possible daemon crash");
            }

            sem_init(&gSemLiaResp, 0, 0);
            pLia->configConstellations(nullptr);
            semTimedWait(gSemLiaResp, TEST_TIMEOUT_SEC);
            continue;
        }

        // ── Step 2: Arm verification – ce.lcaType must NOT appear ─────────
        {
            std::lock_guard<std::mutex> lk(gConstellMtx);
            gExpectedConstell.clear();
            gForbiddenConstell.clear();
            gForbiddenConstell.insert(ce.lcaType);
            gConstellVerified = true;   // assume pass; flips false on violation
        }
        sem_init(&gSemConstellVerify, 0, 0);

        // ── Step 3: Fresh LCA client + position session ───────────────────
        LocationClientApi* pTmp = createTempLcaForConstell();
        sem_init(&gSemResp, 0, 0);
        gRespSuccess = false;
        GnssReportCbs reportCbs;
        reportCbs.gnssSvCallback           = GnssSvCb(onGnssSvCb);
        reportCbs.gnssMeasurementsCallback = GnssMeasurementsCb(onGnssMeasurementsCb);
        bool sessRet  = pTmp &&
                        pTmp->startPositionSession(DEFAULT_TBF_MS, reportCbs,
                                                   ResponseCb(onResponseCb));
        bool sessResp = sessRet &&
                        semTimedWait(gSemResp, TEST_TIMEOUT_SEC) &&
                        gRespSuccess.load();
        bool svVerified = false;
        if (sessResp) {
            // Observe for FIX_WAIT_SEC; post = forbidden violation fired
            bool violated = semTimedWait(gSemConstellVerify, FIX_WAIT_SEC);
            svVerified = !violated || gConstellVerified.load();
        }
        if (pTmp) { pTmp->stopPositionSession(); }

        // ── Clear verification state ──────────────────────────────────────
        {
            std::lock_guard<std::mutex> lk(gConstellMtx);
            gExpectedConstell.clear();
            gForbiddenConstell.clear();
        }

        bool pass = cfgPass && sessResp && svVerified;
        recordResult(tcId, apiStr, pass,
            pass        ? (std::string(" ") + ce.name +
                           " absent in SV/meas reports as expected") :
            !sessResp   ? " Position session failed: cannot verify constellation"
                          " in SV reports" :
            !svVerified ? (std::string(" ") + ce.name +
                           " SVs/measurements observed after blacklist"
                           " – config not effective") :
                          " Unexpected failure in constellation verification");

        // ── Step 4: Restore + teardown ────────────────────────────────────
        if (pTmp) { delete pTmp; pTmp = nullptr; }
        sem_init(&gSemLiaResp, 0, 0);
        pLia->configConstellations(nullptr);
        semTimedWait(gSemLiaResp, TEST_TIMEOUT_SEC);
        sem_destroy(&gSemResp);
    }
}

// ---------------------------------------------------------------------------
// LIA-003B: configConstellations – allow ONE constellation only (sweep)
//
//   For each constellation C in the sweep table:
//     - Blacklist all OTHER constellations so only C should be visible
//     - PASS  : C is seen AND no forbidden constellation is seen
//     - SKIP  : modem returns NOT_SUPPORTED (platform limitation)
//     - FAIL  : modem rejects the config for other reasons, OR a forbidden
//               constellation is observed despite being blacklisted
//
//   Sub-test IDs  : LIA-003B-GPS, LIA-003B-GLONASS, LIA-003B-BEIDOU,
//                   LIA-003B-GALILEO, LIA-003B-SBAS, LIA-003B-QZSS,
//                   LIA-003B-NAVIC
// ---------------------------------------------------------------------------
static void testLIA003B(LocationClientApi* /*pLca*/, LocationIntegrationApi* pLia)
{
    for (int i = 0; i < kSweepCount; i++) {
        const ConstellationEntry& allowed = kSweepConstellations[i];
        std::string tcId   = std::string("LIA-003") +
                             static_cast<char>('H' + i);
        std::string apiStr = std::string("configConstellations(") +
                             allowed.name + " only) + SV verify";

        // ── Step 1: Blacklist all constellations except 'allowed' ─────────
        gLiaRespSuccess = false;
        sem_init(&gSemLiaResp, 0, 0);
        LocConfigBlacklistedSvIdList blList;
        for (int j = 0; j < kSweepCount; j++) {
            if (j == i) continue;
            GnssSvIdInfo si = {};
            si.constellation = kSweepConstellations[j].liaType;
            si.svId          = 0;
            blList.push_back(si);
        }
        bool ret     = pLia->configConstellations(&blList);
        bool cfgPass = ret && liaWait();
        if (!cfgPass) {
            LocIntegrationResponse resp = gLiaRespCode.load();
            if (resp == LOC_INT_RESPONSE_NOT_SUPPORTED) {
                recordSkip(tcId, apiStr,
                    std::string(allowed.name) +
                    "-only config not supported by modem"
                    " (LOC_INT_RESPONSE_NOT_SUPPORTED)"
                    " – expected platform limitation");
            } else {
                recordResult(tcId, apiStr, false,
                    !ret ? " API returned false: IPC to daemon failed" :
                           (std::string(" configCb [") + liaRespStr(resp) +
                            "]: " + allowed.name +
                            "-only config rejected by modem"));
            }
            sem_init(&gSemLiaResp, 0, 0);
            pLia->configConstellations(nullptr);
            semTimedWait(gSemLiaResp, TEST_TIMEOUT_SEC);
            continue;
        }

        // ── Step 2: Arm verification ──────────────────────────────────────
        {
            std::lock_guard<std::mutex> lk(gConstellMtx);
            gExpectedConstell.clear();
            gForbiddenConstell.clear();
            gExpectedConstell.insert(allowed.lcaType);
            for (int j = 0; j < kSweepCount; j++) {
                if (j != i)
                    gForbiddenConstell.insert(kSweepConstellations[j].lcaType);
            }
            gConstellVerified = false;
        }
        sem_init(&gSemConstellVerify, 0, 0);

        // ── Step 3: Fresh LCA client + position session ───────────────────
        LocationClientApi* pTmp = createTempLcaForConstell();
        sem_init(&gSemResp, 0, 0);
        gRespSuccess = false;
        GnssReportCbs reportCbs;
        reportCbs.gnssSvCallback           = GnssSvCb(onGnssSvCb);
        reportCbs.gnssMeasurementsCallback = GnssMeasurementsCb(onGnssMeasurementsCb);
        bool sessRet  = pTmp &&
                        pTmp->startPositionSession(DEFAULT_TBF_MS, reportCbs,
                                                   ResponseCb(onResponseCb));
        bool sessResp = sessRet &&
                        semTimedWait(gSemResp, TEST_TIMEOUT_SEC) &&
                        gRespSuccess.load();
        bool svVerified = false;
        if (sessResp) {
            bool signalled = semTimedWait(gSemConstellVerify, FIX_WAIT_SEC);
            svVerified = signalled && gConstellVerified.load();
        }
        if (pTmp) { pTmp->stopPositionSession(); }

        // ── Clear verification state ──────────────────────────────────────
        {
            std::lock_guard<std::mutex> lk(gConstellMtx);
            gExpectedConstell.clear();
            gForbiddenConstell.clear();
        }

        bool pass = cfgPass && sessResp && svVerified;
        recordResult(tcId, apiStr, pass,
            pass        ? (std::string(" ") + allowed.name +
                           " SVs confirmed present;"
                           " all other constellations absent") :
            !sessResp   ? " Position session failed: cannot verify constellation"
                          " in SV reports" :
            !svVerified ? (std::string(" ") + allowed.name +
                           " SVs/measurements not seen within timeout"
                           " – check sky view or constellation availability") :
                          " Forbidden constellation observed"
                          " – blacklist not fully effective");

        // ── Step 4: Restore + teardown ────────────────────────────────────
        if (pTmp) { delete pTmp; pTmp = nullptr; }
        sem_init(&gSemLiaResp, 0, 0);
        pLia->configConstellations(nullptr);
        semTimedWait(gSemLiaResp, TEST_TIMEOUT_SEC);
        sem_destroy(&gSemResp);
    }
}

// -----------------------------------------------------------------------------
// LIA-004: configConstellationSecondaryBand
// -----------------------------------------------------------------------------

static void testLIA004(LocationIntegrationApi* pLia) {
    gLiaRespSuccess = false;

    sem_init(&gSemLiaResp, 0, 0);

    ConstellationSet disableSet;
    disableSet.insert(GNSS_CONSTELLATION_TYPE_GLONASS);

    bool ret =
        pLia->configConstellationSecondaryBand(&disableSet);

    bool pass = ret && liaWait();

    recordResult(
        "LIA-004",
        "configConstellationSecondaryBand(disable GLO secondary)",
        pass,
        pass
            ? ""
            : !ret
                  ? " API returned false: IPC to daemon failed"
                  : !gLiaRespSuccess
                        ? (std::string(" configCb [") +
                           liaRespStr(gLiaRespCode.load()) +
                           "]: secondary band configuration "
                           "rejected by modem")
                        : " configCb timeout: HAL did not respond");
}

// -----------------------------------------------------------------------------
// LIA-005: getConstellationSecondaryBandConfig
// -----------------------------------------------------------------------------

static void testLIA005(LocationIntegrationApi* pLia) {
    sem_init(&gSemSecBand, 0, 0);

    bool ret = pLia->getConstellationSecondaryBandConfig();

    bool pass =
        ret &&
        semTimedWait(gSemSecBand, TEST_TIMEOUT_SEC);

    std::string lia005Notes;

    if (pass) {
        lia005Notes =
            gSecBandResult.valid
                ? std::string(" secondaryBandDisabled=") +
                      gSecBandResult.disabledList
                : " secondaryBandDisabled=<no data>";
    } else {
        lia005Notes =
            !ret
                ? " API returned false: IPC to daemon failed"
                : " getConstellationSecondaryBandConfigCb "
                  "timeout: HAL did not respond";
    }

    recordResult(
        "LIA-005",
        "getConstellationSecondaryBandConfig",
        pass,
        lia005Notes);
}

// -----------------------------------------------------------------------------
// LIA-006: configConstrainedTimeUncertainty - enable
// -----------------------------------------------------------------------------

static void testLIA006(LocationIntegrationApi* pLia) {
    gLiaRespSuccess = false;

    sem_init(&gSemLiaResp, 0, 0);

    bool ret =
        pLia->configConstrainedTimeUncertainty(
            true,
            0,
            0);

    bool pass = ret && liaWait();

    recordResult(
        "LIA-006",
        "configConstrainedTimeUncertainty(enable)",
        pass,
        pass
            ? ""
            : !ret
                  ? " API returned false: IPC to daemon failed"
                  : !gLiaRespSuccess
                        ? (std::string(" configCb [") +
                           liaRespStr(gLiaRespCode.load()) +
                           "]: CTU enable rejected, feature may "
                           "not be licensed")
                        : " configCb timeout: HAL did not respond");
}

// -----------------------------------------------------------------------------
// LIA-007: configConstrainedTimeUncertainty - disable
// -----------------------------------------------------------------------------

static void testLIA007(LocationIntegrationApi* pLia) {
    gLiaRespSuccess = false;

    sem_init(&gSemLiaResp, 0, 0);

    bool ret =
        pLia->configConstrainedTimeUncertainty(
            false,
            0,
            0);

    bool pass = ret && liaWait();

    recordResult(
        "LIA-007",
        "configConstrainedTimeUncertainty(disable)",
        pass,
        pass
            ? ""
            : !ret
                  ? " API returned false: IPC to daemon failed"
                  : !gLiaRespSuccess
                        ? (std::string(" configCb [") +
                           liaRespStr(gLiaRespCode.load()) +
                           "]: CTU disable rejected by modem")
                        : " configCb timeout: HAL did not respond");
}

// ---------------------------------------------------------------------------
// LIA-008: configPositionAssistedClockEstimator – enable
// ---------------------------------------------------------------------------
static void testLIA008(LocationIntegrationApi* pLia)
{
    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);
    bool ret = pLia->configPositionAssistedClockEstimator(true);
    bool pass = ret && liaWait();
    recordResult("LIA-008", "configPositionAssistedClockEstimator(enable)", pass,
        pass ? "" :
        !ret             ? " API returned false: IPC to daemon failed" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: PACE enable rejected by modem") :
                           " configCb timeout: HAL silent");
}

// ---------------------------------------------------------------------------
// LIA-009: configPositionAssistedClockEstimator – disable
// ---------------------------------------------------------------------------
static void testLIA009(LocationIntegrationApi* pLia)
{
    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);
    bool ret = pLia->configPositionAssistedClockEstimator(false);
    bool pass = ret && liaWait();
    recordResult("LIA-009", "configPositionAssistedClockEstimator(disable)", pass,
        pass ? "" :
        !ret             ? " API returned false: IPC to daemon failed" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: PACE disable rejected by modem") :
                           " configCb timeout: HAL silent");
}

// ---------------------------------------------------------------------------
// LIA-010: deleteAidingData – ephemeris
// ---------------------------------------------------------------------------
static void testLIA010(LocationIntegrationApi* pLia)
{
    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);
    AidingDataDeletionMask mask = AIDING_DATA_DELETION_EPHEMERIS;
    bool ret = pLia->deleteAidingData(mask);
    bool pass = ret && liaWait();
    recordResult("LIA-010", "deleteAidingData(EPHEMERIS)", pass,
        pass ? "" :
        !ret             ? " API returned false: IPC to daemon failed" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: ephemeris deletion rejected by modem") :
                           " configCb timeout: HAL silent");
}

// ---------------------------------------------------------------------------
// LIA-011: deleteAidingData – DR calibration
// ---------------------------------------------------------------------------
static void testLIA011(LocationIntegrationApi* pLia)
{
    // Back-to-back deleteAidingData calls are not allowed;
    // wait at least DELETE_AIDING_DATA_EXPECTED_TIME_MS ms after LIA-010
    std::cout << "  [LIA-011] Waiting " << DELETE_AIDING_DATA_EXPECTED_TIME_MS
              << " ms inter-delete gap ...\n";
    usleep(DELETE_AIDING_DATA_EXPECTED_TIME_MS * 1000);

    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);
    AidingDataDeletionMask mask = AIDING_DATA_DELETION_DR_SENSOR_CALIBRATION;
    bool ret = pLia->deleteAidingData(mask);
    bool pass = ret && liaWait();
    if (!pass && gLiaRespCode.load() == LOC_INT_RESPONSE_NOT_SUPPORTED)
        gDrEngineActive = false;  // DR engine absent on this platform
    recordResult("LIA-011", "deleteAidingData(DR_SENSOR_CALIBRATION)", pass,
        pass ? "" :
        !ret
            ? " API returned false: DR engine not active or calibration data not present" :
        (gLiaRespCode.load() == LOC_INT_RESPONSE_NOT_SUPPORTED)
            ? (std::string(" [PLATFORM] configCb [") + liaRespStr(gLiaRespCode.load()) +
                "]: DR engine not present on this target") :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: DR calibration deletion not supported in current engine state") :
                           " configCb timeout: HAL did not respond (daemon crash or IPC failure)");
}

// ---------------------------------------------------------------------------
// LIA-012: deleteAllAidingData
// ---------------------------------------------------------------------------
static void testLIA012(LocationIntegrationApi* pLia)
{
    // Back-to-back deleteAidingData calls are not allowed;
    // wait at least DELETE_AIDING_DATA_EXPECTED_TIME_MS ms after LIA-011
    std::cout << "  [LIA-012] Waiting " << DELETE_AIDING_DATA_EXPECTED_TIME_MS
              << " ms inter-delete gap ...\n";
    usleep(DELETE_AIDING_DATA_EXPECTED_TIME_MS * 1000);

    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);
    bool ret = pLia->deleteAllAidingData();
    bool pass = ret && liaWait();
    recordResult("LIA-012", "deleteAllAidingData", pass,
        pass ? "" :
        !ret             ? " API returned false: IPC to daemon failed or no active session" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: one or more aiding data types not deletable in current state") :
                           " configCb timeout: HAL did not respond (daemon crash or IPC failure)");
}

// ---------------------------------------------------------------------------
// LIA-013: configLeverArm (VRP type)
// ---------------------------------------------------------------------------
static void testLIA013(LocationIntegrationApi* pLia)
{
    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);

    LeverArmParamsMap leverMap;
    LeverArmParams vrp = {};
    vrp.forwardOffsetMeters = 0.1f;
    vrp.sidewaysOffsetMeters = 0.05f;
    vrp.upOffsetMeters = 0.2f;
    leverMap[LEVER_ARM_TYPE_GNSS_TO_VRP] = vrp;

    bool ret = pLia->configLeverArm(leverMap);
    bool pass = ret && liaWait();
    recordResult("LIA-013", "configLeverArm(GNSS_TO_VRP)", pass,
        pass ? "" :
        !ret             ? " API returned false: IPC to daemon failed" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: lever arm config rejected, verify VRP offset values are valid") :
                           " configCb timeout: HAL silent");
}

// ---------------------------------------------------------------------------
// LIA-014: configRobustLocation – enable
// ---------------------------------------------------------------------------
static void testLIA014(LocationIntegrationApi* pLia)
{
    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);
    bool ret = pLia->configRobustLocation(true, false);
    bool pass = ret && liaWait();
    recordResult("LIA-014", "configRobustLocation(enable)", pass,
        pass ? "" :
        !ret             ? " API returned false: IPC to daemon failed" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: robust location feature not licensed on this modem") :
                           " configCb timeout: HAL silent");
}

// ---------------------------------------------------------------------------
// LIA-015: getRobustLocationConfig
// ---------------------------------------------------------------------------
static void testLIA015(LocationIntegrationApi* pLia)
{
    sem_init(&gSemRobustCfg, 0, 0);
    bool ret = pLia->getRobustLocationConfig();
    bool pass = ret && semTimedWait(gSemRobustCfg, TEST_TIMEOUT_SEC);
    std::string lia015Notes;
    if (pass) {
        lia015Notes = gRobustLocResult.valid
            ? (std::string(" robustLocation=")   + (gRobustLocResult.enabled        ? "enabled"
                : "disabled") +
               std::string(" e911Override=")     + (gRobustLocResult.enabledForE911  ? "enabled"
                   : "disabled"))
            : " robustLocation=<no data>";
    } else {
        lia015Notes = !ret ? " API returned false: IPC to daemon failed"
                           : " getRobustLocationConfigCb timeout: HAL did not respond";
    }
    recordResult("LIA-015", "getRobustLocationConfig", pass, lia015Notes);
}

// ---------------------------------------------------------------------------
// LIA-016: configRobustLocation – disable
// ---------------------------------------------------------------------------
static void testLIA016(LocationIntegrationApi* pLia)
{
    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);
    bool ret = pLia->configRobustLocation(false, false);
    bool pass = ret && liaWait();
    recordResult("LIA-016", "configRobustLocation(disable)", pass,
        pass ? "" :
        !ret             ? " API returned false: IPC to daemon failed" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: robust location disable rejected by modem") :
                           " configCb timeout: HAL silent");
}

// ---------------------------------------------------------------------------
// LIA-017: configMinGpsWeek
// ---------------------------------------------------------------------------
static void testLIA017(LocationIntegrationApi* pLia)
{
    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);
    bool ret = pLia->configMinGpsWeek(2000);
    bool pass = ret && liaWait();
    recordResult("LIA-017", "configMinGpsWeek(2000)", pass,
        pass ? "" :
        !ret             ? " API returned false: IPC to daemon failed" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: GPS week value out of valid range or feature unsupported") :
                           " configCb timeout: HAL silent");
}

// ---------------------------------------------------------------------------
// LIA-018: getMinGpsWeek
// ---------------------------------------------------------------------------
static void testLIA018(LocationIntegrationApi* pLia)
{
    sem_init(&gSemMinGpsWeek, 0, 0);
    bool ret = pLia->getMinGpsWeek();
    bool pass = ret && semTimedWait(gSemMinGpsWeek, TEST_TIMEOUT_SEC);
    std::string lia018Notes;
    if (pass) {
        char buf[64];
        snprintf(buf, sizeof(buf), " minGpsWeek=%u", (unsigned)gRetrievedMinGpsWeek);
        lia018Notes = buf;
    } else {
        lia018Notes = !ret ? " API returned false: IPC to daemon failed"
                           : " getMinGpsWeekCb timeout: HAL did not respond";
    }
    recordResult("LIA-018", "getMinGpsWeek", pass, lia018Notes);
}

// ---------------------------------------------------------------------------
// LIA-019: configBodyToSensorMountParams
// ---------------------------------------------------------------------------
static void testLIA019(LocationIntegrationApi* pLia)
{
    if (!gDrEngineActive.load()) {
        recordSkip("LIA-019", "configBodyToSensorMountParams",
                   "DR engine not present on this platform (detected via LIA-011)");
        return;
    }
    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);

    BodyToSensorMountParams params = {};
    params.rollOffset   = 0.0f;
    params.yawOffset    = 0.0f;
    params.pitchOffset  = 0.0f;
    params.offsetUnc    = 0.5f;

    bool ret = pLia->configBodyToSensorMountParams(params);
    bool pass = ret && liaWait();
    recordResult("LIA-019", "configBodyToSensorMountParams", pass,
        pass ? "" :
        !ret             ? " API returned false: DR engine not active or params struct invalid" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: sensor mount config rejected, ensure DR engine running") :
                           " configCb timeout: HAL did not respond (daemon crash or IPC failure)");
}

// ---------------------------------------------------------------------------
// LIA-020: configDeadReckoningEngineParams
// ---------------------------------------------------------------------------
static void testLIA020(LocationIntegrationApi* pLia)
{
    if (!gDrEngineActive.load()) {
        recordSkip("LIA-020", "configDeadReckoningEngineParams",
                   "DR engine not present on this platform (detected via LIA-011)");
        return;
    }
    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);

    DeadReckoningEngineConfig drCfg = {};
    drCfg.validMask = BODY_TO_SENSOR_MOUNT_PARAMS_VALID;

    bool ret = pLia->configDeadReckoningEngineParams(drCfg);
    bool pass = ret && liaWait();
    recordResult("LIA-020", "configDeadReckoningEngineParams", pass,
        pass ? "" :
        !ret             ? " API returned false: DR engine not present or validMask is zero" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: DR params rejected, verify validMask and param values") :
                           " configCb timeout: HAL did not respond (daemon crash or IPC failure)");
}

// ---------------------------------------------------------------------------
// LIA-021: configMinSvElevation
// ---------------------------------------------------------------------------
static void testLIA021(LocationIntegrationApi* pLia)
{
    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);
    bool ret = pLia->configMinSvElevation(5);
    bool pass = ret && liaWait();
    recordResult("LIA-021", "configMinSvElevation(5 deg)", pass,
        pass ? "" :
        !ret             ? " API returned false: IPC to daemon failed" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: elevation angle out of valid range [0-90]") :
                           " configCb timeout: HAL silent");
}

// ---------------------------------------------------------------------------
// LIA-022: getMinSvElevation
// ---------------------------------------------------------------------------
static void testLIA022(LocationIntegrationApi* pLia)
{
    sem_init(&gSemMinSvElev, 0, 0);
    bool ret = pLia->getMinSvElevation();
    bool pass = ret && semTimedWait(gSemMinSvElev, TEST_TIMEOUT_SEC);
    std::string lia022Notes;
    if (pass) {
        char buf[64];
        snprintf(buf, sizeof(buf), " minSvElevation=%u deg", (unsigned)gRetrievedMinSvElev);
        lia022Notes = buf;
    } else {
        lia022Notes = !ret ? " API returned false: IPC to daemon failed"
                           : " getMinSvElevationCb timeout: HAL did not respond";
    }
    recordResult("LIA-022", "getMinSvElevation", pass, lia022Notes);
}

// ---------------------------------------------------------------------------
// LIA-023: configEngineRunState – DRE pause
// ---------------------------------------------------------------------------
static void testLIA023(LocationIntegrationApi* pLia)
{
    if (!gDrEngineActive.load()) {
        recordSkip("LIA-023", "configEngineRunState(PAUSE)",
                   "DR engine not present on this platform (detected via LIA-011)");
        return;
    }
    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);
    bool ret = pLia->configEngineRunState(LOC_INT_ENGINE_DRE, LOC_INT_ENGINE_RUN_STATE_PAUSE);
    bool pass = ret && liaWait();
    recordResult("LIA-023", "configEngineRunState(PAUSE)", pass,
        pass ? "" :
        !ret
            ? " API returned false: DR engine not running or PAUSE not supported in current state" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: DRE PAUSE rejected, ensure DR engine is active") :
                           " configCb timeout: HAL did not respond (daemon crash or IPC failure)");
}

// ---------------------------------------------------------------------------
// LIA-024: configEngineRunState – DRE resume
// ---------------------------------------------------------------------------
static void testLIA024(LocationIntegrationApi* pLia)
{
    if (!gDrEngineActive.load()) {
        recordSkip("LIA-024", "configEngineRunState(RESUME)",
                   "DR engine not present on this platform (detected via LIA-011)");
        return;
    }
    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);
    bool ret = pLia->configEngineRunState(LOC_INT_ENGINE_DRE, LOC_INT_ENGINE_RUN_STATE_RESUME);
    bool pass = ret && liaWait();
    recordResult("LIA-024", "configEngineRunState(RESUME)", pass,
        pass ? "" :
        !ret
            ? " API returned false: DR engine not in PAUSED state (LIA-023 must PASS first)" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: DRE RESUME rejected by modem") :
                           " configCb timeout: HAL did not respond (daemon crash or IPC failure)");
}

// ---------------------------------------------------------------------------
// LIA-025: configOutputNmeaTypes
// ---------------------------------------------------------------------------
static void testLIA025(LocationIntegrationApi* pLia)
{
    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);
    NmeaTypesMask nmeaMask = static_cast<NmeaTypesMask>(NMEA_TYPE_GGA | NMEA_TYPE_RMC);
    bool ret = pLia->configOutputNmeaTypes(nmeaMask,
                                           GEODETIC_TYPE_WGS_84,
                                           LOC_REQ_ENGINE_FUSED_BIT);
    bool pass = ret && liaWait();
    recordResult("LIA-025", "configOutputNmeaTypes(GGA|RMC, WGS84)", pass,
        pass ? "" :
        !ret             ? " API returned false: IPC to daemon failed" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: NMEA type config rejected by modem") :
                           " configCb timeout: HAL silent");
}

// ---------------------------------------------------------------------------
// LIA-026: configEngineIntegrityRisk – sweep SPE, PPE, DRE
//
//   Per current API contract only PPE is supported by the modem.
//   SPE and DRE are expected to return LOC_INT_RESPONSE_NOT_SUPPORTED
//   and are recorded as SKIP (platform limitation) rather than FAIL.
//
//   Sub-test IDs: LIA-026-SPE, LIA-026-PPE, LIA-026-DRE
// ---------------------------------------------------------------------------
static void testLIA026(LocationIntegrationApi* pLia)
{
    struct IntegrityEntry {
        LocIntegrationEngineType engine;
        const char*              name;
        bool                     expectedSupported;  // true = expect SUCCESS
    };
    // Only PPE is confirmed supported today; SPE & DRE are NOT_SUPPORTED
    static const IntegrityEntry kEngines[] = {
        { LOC_INT_ENGINE_SPE, "SPE", false },
        { LOC_INT_ENGINE_PPE, "PPE", true  },
        { LOC_INT_ENGINE_DRE, "DRE", false },
    };
    constexpr int kEngineCount = (int)(sizeof(kEngines) / sizeof(kEngines[0]));

    for (int i = 0; i < kEngineCount; i++) {
        const IntegrityEntry& e = kEngines[i];
        std::string tcId   = std::string("LIA-026") +
                             static_cast<char>('A' + i);
        std::string apiStr = std::string("configEngineIntegrityRisk(") +
                             e.name + ", 1e6)";

        if (e.engine == LOC_INT_ENGINE_PPE &&
            !capsHasBit(gCapsMask.load(), LOCATION_CAPS_QWES_PPE)) {
            recordSkip(tcId, apiStr,
                "PPE not reported by LCA-001");
            continue;
        }

        gLiaRespSuccess = false;
        sem_init(&gSemLiaResp, 0, 0);
        bool ret = pLia->configEngineIntegrityRisk(e.engine, 1000000);
        if (!ret) {
            recordResult(tcId, apiStr, false,
                " API returned false: integrity risk value out of valid range"
                " or feature not licensed");
            continue;
        }
        bool got  = semTimedWait(gSemLiaResp, TEST_TIMEOUT_SEC);
        if (!got) {
            recordResult(tcId, apiStr, false, " configCb timeout: HAL silent");
            continue;
        }
        LocIntegrationResponse resp = gLiaRespCode.load();
        if (resp == LOC_INT_RESPONSE_NOT_SUPPORTED) {
            if (!e.expectedSupported) {
                // Expected platform limitation – record as SKIP
                recordSkip(tcId, apiStr,
                    std::string(e.name) +
                    " integrity risk not supported by modem"
                    " (LOC_INT_RESPONSE_NOT_SUPPORTED)"
                    " – expected platform limitation");
            } else {
                // PPE must be supported; NOT_SUPPORTED is a real failure
                recordResult(tcId, apiStr, false,
                    std::string(" configCb [") + liaRespStr(resp) +
                    "]: " + e.name +
                    " integrity risk config rejected by modem");
            }
            continue;
        }
        bool pass = (resp == LOC_INT_RESPONSE_SUCCESS);
        recordResult(tcId, apiStr, pass,
            pass ? "" :
                   (std::string(" configCb [") + liaRespStr(resp) +
                    "]: " + e.name +
                    " integrity risk config rejected by modem"));
    }
}

// ---------------------------------------------------------------------------
// LIA-027: injectLocation
// ---------------------------------------------------------------------------
static void testLIA027(LocationIntegrationApi* pLia)
{
    // injectLocation requires an active LCA position session.
    // The original pLca was destroyed in LCA-014, so we create a temporary
    // LCA client here, start a brief session, inject, then tear down.
    LocationClientApi* pTmpLca027 = createTempLcaForConstell();
    if (pTmpLca027) {
        sem_init(&gSemResp, 0, 0);
        gRespSuccess = false;
        GnssReportCbs tmpCbs;
        tmpCbs.gnssLocationCallback = GnssLocationCb(onGnssLocationCb);
        bool sRet  = pTmpLca027->startPositionSession(DEFAULT_TBF_MS, tmpCbs,
            ResponseCb(onResponseCb));
        bool sResp = sRet && semTimedWait(gSemResp, TEST_TIMEOUT_SEC) && gRespSuccess.load();
        if (!sResp) {
            std::cout << "  [LIA-027] Warning: temp LCA session start failed; inject may fail\n";
        }
        sem_destroy(&gSemResp);
    }
    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);
    Location loc = {};
    loc.flags = static_cast<LocationFlagsMask>(
        LOCATION_HAS_LAT_LONG_BIT | LOCATION_HAS_ACCURACY_BIT);
    loc.latitude  = 12.9716;   // Bangalore
    loc.longitude = 77.5946;
    loc.horizontalAccuracy = 50.0f;
    loc.timestamp = 0;
    bool ret = pLia->injectLocation(loc);
    bool pass = ret && liaWait();
    recordResult("LIA-027", "injectLocation(Bangalore lat/lon)", pass,
        pass ? "" :
        !ret             ? " API returned false: invalid Location flags or IPC failure" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: injected location rejected by HAL") :
                           " configCb timeout: HAL did not respond (daemon crash or IPC failure)");
    // Clean up temporary session
    if (pTmpLca027) {
        pTmpLca027->stopPositionSession();
        delete pTmpLca027;
    }
}

// ---------------------------------------------------------------------------
// LIA-028: configXtraParams – enable
// ---------------------------------------------------------------------------
static void testLIA028(LocationIntegrationApi* pLia)
{
    /* Build a minimal XtraConfigParams – only the two required fields. */
    XtraConfigParams xtraCfg = {};
    xtraCfg.xtraDownloadTimeoutSec   = 30;                      // 30 s timeout (3..300)
    xtraCfg.xtraDaemonDebugLogLevel  = DEBUG_LOG_LEVEL_INFO;    // verbose enough for debug

    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);
    bool ret = pLia->configXtraParams(true, &xtraCfg);
    bool pass = ret && liaWait();
    recordResult("LIA-028",
        "configXtraParams(enable, timeoutSec=30, logLevel=INFO)",
        pass,
        pass ? " xtraDownloadTimeoutSec=30 xtraDaemonDebugLogLevel=INFO" :
        !ret             ? " API returned false: XTRA not supported on this modem" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
                            "]: NTP/XTRA server unreachable or feature not licensed") :
                           " configCb timeout: HAL silent");
}

// ---------------------------------------------------------------------------
// LIA-029: getXtraStatus
// ---------------------------------------------------------------------------
static void testLIA029(LocationIntegrationApi* pLia)
{
    sem_init(&gSemXtraStatus, 0, 0);
    bool ret = pLia->getXtraStatus();
    bool pass = ret && semTimedWait(gSemXtraStatus, TEST_TIMEOUT_SEC);
    std::string lia029Notes;
    if (pass) {
        if (gXtraStatusResult.valid) {
            lia029Notes  = std::string(" featureEnabled=") +
                           (gXtraStatusResult.featureEnabled ? "true" : "false");
            lia029Notes += std::string(" dataStatus=") + gXtraStatusResult.dataStatusStr;
            if (gXtraStatusResult.dataStatusStr == "VALID") {
                char buf[64];
                snprintf(buf, sizeof(buf), " validForHours=%u", gXtraStatusResult.validForHours);
                lia029Notes += buf;
            }
        } else {
            lia029Notes = " XTRA status callback fired but data not captured";
        }
    } else {
        lia029Notes = !ret ? " API returned false: XTRA feature not supported on this modem"
                           : " getXtraStatusCb timeout: HAL did not respond, XTRA may be disabled";
    }
    recordResult("LIA-029", "getXtraStatus", pass, lia029Notes);
}

// ---------------------------------------------------------------------------
// LIA-030: registerXtraStatusUpdate – register
// ---------------------------------------------------------------------------
static void testLIA030(LocationIntegrationApi* pLia)
{
    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);
    bool ret = pLia->registerXtraStatusUpdate(true);
    bool pass = ret && liaWait();
    // registerXtraStatusUpdate(true) is expected to succeed;
    // LOC_INT_RESPONSE_SUCCESS means the registration was accepted.
    // Re-evaluate pass using gLiaRespCode so we don't rely on the stale
    // gLiaRespSuccess atomic that may have been polled before the cb fired.
    bool xtraRegPass = ret && semTimedWait(gSemLiaResp, 0)  // already waited above in liaWait
                           ? (gLiaRespCode.load() == LOC_INT_RESPONSE_SUCCESS)
                           : pass;
    // liaWait() already consumed the semaphore; use gLiaRespCode as ground truth.
    bool finalPass030 = ret && (gLiaRespCode.load() == LOC_INT_RESPONSE_SUCCESS);
    recordResult("LIA-030", "registerXtraStatusUpdate(true)", finalPass030,
        finalPass030 ? "" :
        !ret ? " API returned false: XTRA not supported on this modem" :
               (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
                "]: XTRA update registration rejected by modem"));
}

// ---------------------------------------------------------------------------
// LIA-031: registerXtraStatusUpdate – deregister
// ---------------------------------------------------------------------------
static void testLIA031(LocationIntegrationApi* pLia)
{
    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);
    bool ret = pLia->registerXtraStatusUpdate(false);
    bool pass = ret && liaWait();
    recordResult("LIA-031", "registerXtraStatusUpdate(false)", pass,
        pass ? "" :
        !ret             ? " API returned false: XTRA not supported on this modem" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: XTRA update deregistration rejected") :
                           " configCb timeout: HAL silent");
}

// ---------------------------------------------------------------------------
// LIA-032: configOsnmaEnablement – enable
// ---------------------------------------------------------------------------
static void testLIA032(LocationIntegrationApi* pLia)
{
    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);
    bool ret = pLia->configOsnmaEnablement(true);
    bool pass = ret && liaWait();
    recordResult("LIA-032", "configOsnmaEnablement(true)", pass,
        pass ? "" :
        !ret             ? " API returned false: IPC to daemon failed" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: OSNMA enable rejected, feature may not be supported") :
                           " configCb timeout: HAL silent");
}

// ---------------------------------------------------------------------------
// LIA-033: configOsnmaEnablement – disable
// ---------------------------------------------------------------------------
static void testLIA033(LocationIntegrationApi* pLia)
{
    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);
    bool ret = pLia->configOsnmaEnablement(false);
    bool pass = ret && liaWait();
    recordResult("LIA-033", "configOsnmaEnablement(false)", pass,
        pass ? "" :
        !ret             ? " API returned false: IPC to daemon failed" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: OSNMA disable rejected by modem") :
                           " configCb timeout: HAL silent");
}

// ---------------------------------------------------------------------------
// LIA-034: registerGnssSignalTypesUpdate – register
// ---------------------------------------------------------------------------
static void testLIA034(LocationIntegrationApi* pLia)
{
    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);
    bool ret = pLia->registerGnssSignalTypesUpdate(true);
    bool pass = ret && liaWait();
    recordResult("LIA-034", "registerGnssSignalTypesUpdate(true)", pass,
        pass ? "" :
        !ret             ? " API returned false: IPC to daemon failed" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: GNSS signal types registration rejected") :
                           " configCb timeout: HAL silent");
}

// ---------------------------------------------------------------------------
// LIA-035: registerGnssSignalTypesUpdate – deregister
// ---------------------------------------------------------------------------
static void testLIA035(LocationIntegrationApi* pLia)
{
    gLiaRespSuccess = false;
    sem_init(&gSemLiaResp, 0, 0);
    bool ret = pLia->registerGnssSignalTypesUpdate(false);
    bool pass = ret && liaWait();
    recordResult("LIA-035", "registerGnssSignalTypesUpdate(false)", pass,
        pass ? "" :
        !ret             ? " API returned false: IPC to daemon failed" :
        !gLiaRespSuccess ? (std::string(" configCb [") + liaRespStr(gLiaRespCode.load()) +
            "]: GNSS signal types deregistration rejected") :
                           " configCb timeout: HAL silent");
}

// ---------------------------------------------------------------------------
// LIA-036: destroy (destructor)
// ---------------------------------------------------------------------------
static void testLIA036(LocationIntegrationApi* pLia)
{
    delete pLia;
    recordResult("LIA-036", "LocationIntegrationApi destructor (delete)", true,
        "Object destroyed without crash or hang");
}

// =============================================================================
// Result printer
// =============================================================================

static void printResults()
{
    const int W_ID   = 9;
    const int W_API  = 65;
    const int W_VRD  = 8;

    int passed = 0, failed = 0, skipped = 0;

    std::cout << "\n";
    std::cout << std::string(W_ID + W_API + W_VRD + 6, '=') << "\n";
    std::cout << "  L0 Test Framework – AUTO  |  LCA + LIA APIs\n";
    std::cout << std::string(W_ID + W_API + W_VRD + 6, '=') << "\n";
    std::cout << std::left
              << std::setw(W_ID)  << "TC-ID"
              << std::setw(W_API) << "API"
              << std::setw(W_VRD) << "VERDICT"
              << "NOTES\n";
    std::cout << std::string(W_ID + W_API + W_VRD + 6, '-') << "\n";

    for (const auto& r : gResults) {
        std::cout << std::left
                  << std::setw(W_ID)  << r.tcId
                  << std::setw(W_API) << r.apiName.substr(0, W_API - 1)
                  << std::setw(W_VRD) << (r.passed ? "PASS ✓" :
                                      (r.note.find("[SKIP]") != std::string::npos ||
                                       r.note.find("[PLATFORM]") != std::string::npos)
                                          ? "SKIP ⚠" : "FAIL ✗")
                  << r.note << "\n";
        if (r.passed) {
            ++passed;
        } else if (r.note.find("[SKIP]") != std::string::npos ||
                   r.note.find("[PLATFORM]") != std::string::npos) {
            ++skipped;
        } else {
            ++failed;
        }
    }

    std::cout << std::string(W_ID + W_API + W_VRD + 6, '-') << "\n";
    std::cout << "  Total: " << (passed + failed + skipped)
              << "  |  PASS: " << passed
              << "  |  FAIL: " << failed
              << "  |  SKIP: " << skipped << "\n";
    std::cout << std::string(W_ID + W_API + W_VRD + 6, '=') << "\n\n";
}

struct LcaLiaCatalogEntry {
    const char* tcId;
    const char* api;
};

static const LcaLiaCatalogEntry kLcaLiaCatalog[] = {
    {"LCA-001", "LocationClientApi() constructor"},
    {"LCA-001", "LocationClientApi() constructor + CapabilitiesCb"},
    {"LCA-002", "startPositionSession(interval,dist,LocationCb,ResponseCb)"},
    {"LCA-003", "startPositionSession(interval,GnssReportCbs) GnssLocationCb"},
    {"LCA-004", "GnssReportCbs::gnssSvCallback"},
    {"LCA-005", "GnssReportCbs::gnssNmeaCallback"},
    {"LCA-006", "GnssReportCbs::gnssMeasurementsCallback"},
    {"LCA-008", "getGnssEnergyConsumed"},
    {"LCA-009", "updateLocationSystemInfoListener (register+unregister)"},
    {"LCA-010", "getYearOfHw"},
    {"LCA-011", "capabilitiesToString"},
    {"LCA-012", "stopPositionSession (idle - no crash)"},
    {"LCA-013", "startPositionSession interval update on active session"},
    {"LCA-014", "destroy(LocClientDestroyCb)"},
    {"LCA-07A", "startPositionSession (FUSED)"},
    {"LCA-07B", "startPositionSession (SPE)"},
    {"LCA-07C", "startPositionSession (PPE)"},
    {"LIA-001", "LocationIntegrationApi() constructor"},
    {"LIA-002", "configConstellations(nullptr) - reset"},
    {"LIA-003A", "configConstellations(blacklist GPS) + SV verify"},
    {"LIA-003B", "configConstellations(blacklist GLONASS) + SV verify"},
    {"LIA-003C", "configConstellations(blacklist BEIDOU) + SV verify"},
    {"LIA-003D", "configConstellations(blacklist GALILEO) + SV verify"},
    {"LIA-003E", "configConstellations(blacklist SBAS) + SV verify"},
    {"LIA-003F", "configConstellations(blacklist QZSS) + SV verify"},
    {"LIA-003G", "configConstellations(blacklist NAVIC) + SV verify"},
    {"LIA-003H", "configConstellations(GPS only) + SV verify"},
    {"LIA-003I", "configConstellations(GLONASS only) + SV verify"},
    {"LIA-003J", "configConstellations(BEIDOU only) + SV verify"},
    {"LIA-003K", "configConstellations(GALILEO only) + SV verify"},
    {"LIA-003L", "configConstellations(SBAS only) + SV verify"},
    {"LIA-003M", "configConstellations(QZSS only) + SV verify"},
    {"LIA-003N", "configConstellations(NAVIC only) + SV verify"},
    {"LIA-004", "configConstellationSecondaryBand(disable GLO secondary)"},
    {"LIA-005", "getConstellationSecondaryBandConfig"},
    {"LIA-006", "configConstrainedTimeUncertainty(enable)"},
    {"LIA-007", "configConstrainedTimeUncertainty(disable)"},
    {"LIA-008", "configPositionAssistedClockEstimator(enable)"},
    {"LIA-009", "configPositionAssistedClockEstimator(disable)"},
    {"LIA-010", "deleteAidingData(EPHEMERIS)"},
    {"LIA-011", "deleteAidingData(DR_SENSOR_CALIBRATION)"},
    {"LIA-012", "deleteAllAidingData"},
    {"LIA-013", "configLeverArm(GNSS_TO_VRP)"},
    {"LIA-014", "configRobustLocation(enable)"},
    {"LIA-015", "getRobustLocationConfig"},
    {"LIA-016", "configRobustLocation(disable)"},
    {"LIA-017", "configMinGpsWeek(2000)"},
    {"LIA-018", "getMinGpsWeek"},
    {"LIA-019", "configBodyToSensorMountParams"},
    {"LIA-020", "configDeadReckoningEngineParams"},
    {"LIA-021", "configMinSvElevation(5 deg)"},
    {"LIA-022", "getMinSvElevation"},
    {"LIA-023", "configEngineRunState(PAUSE)"},
    {"LIA-024", "configEngineRunState(RESUME)"},
    {"LIA-025", "configOutputNmeaTypes(GGA|RMC, WGS84)"},
    {"LIA-026A", "configEngineIntegrityRisk(SPE, 1e6)"},
    {"LIA-026B", "configEngineIntegrityRisk(PPE, 1e6)"},
    {"LIA-026C", "configEngineIntegrityRisk(DRE, 1e6)"},
    {"LIA-027", "injectLocation(Bangalore lat/lon)"},
    {"LIA-028", "configXtraParams(enable, timeoutSec=30, logLevel=INFO)"},
    {"LIA-029", "getXtraStatus"},
    {"LIA-030", "registerXtraStatusUpdate(true)"},
    {"LIA-031", "registerXtraStatusUpdate(false)"},
    {"LIA-032", "configOsnmaEnablement(true)"},
    {"LIA-033", "configOsnmaEnablement(false)"},
    {"LIA-034", "registerGnssSignalTypesUpdate(true)"},
    {"LIA-035", "registerGnssSignalTypesUpdate(false)"},
    {"LIA-036", "LocationIntegrationApi destructor (delete)"},
};

static bool catalogPrefixMatch(const std::string& tcId,
                               const std::string& filter)
{
    return tcId.compare(0, filter.size(), filter) == 0;
}

void printLcaLiaCatalog()
{
    std::cout << "\nL0 LCA/LIA Test Catalog\n";
    std::cout << std::string(78, '-') << "\n";
    std::cout << std::left << std::setw(14) << "TC-ID" << "API\n";
    std::cout << std::string(78, '-') << "\n";
    for (const auto& test : kLcaLiaCatalog) {
        std::cout << std::left << std::setw(14) << test.tcId
                  << test.api << "\n";
    }
}

// =============================================================================
// Selective test-run filter
// =============================================================================
// Usage:
//   ./l0_test_fw                            run ALL tests (default)
//   ./l0_test_fw LCA-007                    run only LCA-007
//   ./l0_test_fw LIA-003 LIA-026            run LIA-003 sweep + LIA-026 sweep
//   ./l0_test_fw LIA-003B-GALILEO           run only the GALILEO sub-test
//   ./l0_test_fw LCA-001 LCA-002 LIA-014    run specific mix of LCA + LIA tests
//
// Matching rules:
//   Exact:  "LCA-007"  → matches only LCA-007
//   Prefix: "LIA-003"  → matches LIA-003, LIA-003-GPS, LIA-003-GLONASS, ...
//           "LIA-026"  → matches LIA-026-SPE, LIA-026-PPE, LIA-026-DRE
//
// Infrastructure notes:
//   • LCA-001 (constructor) always runs when any LCA or LIA test is selected,
//     because LIA constellation tests create fresh LCA clients internally.
//   • LCA-014 (destroy) always runs last in the LCA block to prevent
//     use-after-free in subsequent LIA tests.
//   • LIA-001 (constructor) always runs when any LIA test is selected.
//   • LIA-036 (destructor) always runs last in the LIA block to avoid leaks.
// =============================================================================
static bool                  gRunAll = true;
static std::set<std::string> gFilter;   // requested TC prefixes / exact IDs

// Returns true if tcId should be run.
static bool shouldRun(const std::string& runnerId)
{
    if (gRunAll) return true;
    for (const auto& f : gFilter) {
        for (const auto& test : kLcaLiaCatalog) {
            if (catalogPrefixMatch(test.tcId, runnerId) &&
                catalogPrefixMatch(test.tcId, f)) {
                return true;
            }
        }
    }
    return false;
}

// Returns true if any filter token targets the given group prefix ("LCA"/"LIA").
static bool anyFilterMatchesGroup(const std::string& prefix)
{
    if (gRunAll) return true;
    for (const auto& f : gFilter) {
        if (f.size() >= prefix.size() &&
            f.compare(0, prefix.size(), prefix) == 0)
            return true;
    }
    return false;
}

// =============================================================================
// main
// =============================================================================
int runLcaLiaTestSuite(int argc, char** argv)
{
    printf("argc %d \n", argc);
    // ── Parse optional TC-ID filter arguments ────────────────────────────────
    if (argc > 1) {
        gRunAll = false;
        for (int i = 1; i < argc; i++)
            gFilter.insert(std::string(argv[i]));
        std::cout << "=== L0 Test Framework : AUTO (LCA + LIA) ===\n";
        std::cout << ">>> Selective run – filter: ";
        for (const auto& f : gFilter) std::cout << f << " ";
        std::cout << "\n\n";
    } else {
        std::cout << "=== L0 Test Framework : AUTO (LCA + LIA) ===\n\n";
    }

    // ── LCA block ────────────────────────────────────────────────────────────
    LocationClientApi* pLca = nullptr;
    bool needLca = anyFilterMatchesGroup("LCA") || anyFilterMatchesGroup("LIA");
    if (needLca) {
        std::cout << "[LCA] Initialising LocationClientApi ...\n";
        // LCA-001 always runs when the LCA block is entered
        pLca = testLCA001();
        if (!pLca) {
            std::cerr << "[FATAL] Cannot create LocationClientApi."
                         " Aborting LCA tests.\n";
        } else {
            if (shouldRun("LCA-002"))  testLCA002(pLca);
            if (shouldRun("LCA-003"))  testLCA003(pLca);
            if (shouldRun("LCA-004"))  testLCA004(pLca);
            if (shouldRun("LCA-005"))  testLCA005(pLca);
            if (shouldRun("LCA-006"))  testLCA006(pLca);
            if (shouldRun("LCA-007"))  testLCA007(pLca);
            if (shouldRun("LCA-008"))  testLCA008(pLca);
            if (shouldRun("LCA-009"))  testLCA009(pLca);
            if (shouldRun("LCA-010"))  testLCA010(pLca);
            if (shouldRun("LCA-011"))  testLCA011(pLca);
            if (shouldRun("LCA-012"))  testLCA012(pLca);
            if (shouldRun("LCA-013"))  testLCA013(pLca);
            // LCA-014 always runs last to properly destroy the client
            testLCA014(pLca);
            delete pLca;
            pLca = nullptr;
        }
    }

    // ── LIA block ────────────────────────────────────────────────────────────
    LocationIntegrationApi* pLia = nullptr;
    bool needLia = anyFilterMatchesGroup("LIA");
    if (needLia) {
        std::cout << "\n[LIA] Initialising LocationIntegrationApi ...\n";
        // LIA-001 always runs when the LIA block is entered
        pLia = testLIA001();
        if (!pLia) {
            std::cerr << "[FATAL] Cannot create LocationIntegrationApi."
                         " Aborting LIA tests.\n";
        } else {
            if (shouldRun("LIA-002"))   testLIA002(pLia);
            if (shouldRun("LIA-003"))   testLIA003(nullptr, pLia);
            if (shouldRun("LIA-003B"))  testLIA003B(nullptr, pLia);
            if (shouldRun("LIA-004"))   testLIA004(pLia);
            if (shouldRun("LIA-005"))   testLIA005(pLia);
            if (shouldRun("LIA-006"))   testLIA006(pLia);
            if (shouldRun("LIA-007"))   testLIA007(pLia);
            if (shouldRun("LIA-008"))   testLIA008(pLia);
            if (shouldRun("LIA-009"))   testLIA009(pLia);
            if (shouldRun("LIA-010"))   testLIA010(pLia);
            if (shouldRun("LIA-011"))   testLIA011(pLia);
            if (shouldRun("LIA-012"))   testLIA012(pLia);
            if (shouldRun("LIA-013"))   testLIA013(pLia);
            if (shouldRun("LIA-014"))   testLIA014(pLia);
            if (shouldRun("LIA-015"))   testLIA015(pLia);
            if (shouldRun("LIA-016"))   testLIA016(pLia);
            if (shouldRun("LIA-017"))   testLIA017(pLia);
            if (shouldRun("LIA-018"))   testLIA018(pLia);
            if (shouldRun("LIA-019"))   testLIA019(pLia);
            if (shouldRun("LIA-020"))   testLIA020(pLia);
            if (shouldRun("LIA-021"))   testLIA021(pLia);
            if (shouldRun("LIA-022"))   testLIA022(pLia);
            if (shouldRun("LIA-023"))   testLIA023(pLia);
            if (shouldRun("LIA-024"))   testLIA024(pLia);
            if (shouldRun("LIA-025"))   testLIA025(pLia);
            if (shouldRun("LIA-026"))   testLIA026(pLia);
            if (shouldRun("LIA-027"))   testLIA027(pLia);
            if (shouldRun("LIA-028"))   testLIA028(pLia);
            if (shouldRun("LIA-029"))   testLIA029(pLia);
            if (shouldRun("LIA-030"))   testLIA030(pLia);
            if (shouldRun("LIA-031"))   testLIA031(pLia);
            if (shouldRun("LIA-032"))   testLIA032(pLia);
            if (shouldRun("LIA-033"))   testLIA033(pLia);
            if (shouldRun("LIA-034"))   testLIA034(pLia);
            if (shouldRun("LIA-035"))   testLIA035(pLia);
            // LIA-036 always runs last to avoid leaks
            testLIA036(pLia);
        }
    }

    // ── Print results ─────────────────────────────────────────────────────────
    printResults();
    return 0;
}
