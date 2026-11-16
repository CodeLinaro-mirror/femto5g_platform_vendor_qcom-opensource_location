/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

/*=============================================================================
  Include Files
  ===========================================================================*/
#include <sns_client.pb.h>
#include <qsh_location.pb.h>
#include <loc_pla.h>
#include <loc_cfg.h>
#include <loc_log.h>
#include <log_util.h>
#include <map>
#include <time.h>
#include <sys/select.h>
#include <qsh_utils_suid_util.h>

/*=============================================================================
  Macro Definitions
  ===========================================================================*/

#undef LOG_NDEBUG
#define LOG_NDEBUG 0

#undef LOG_TAG
#define LOG_TAG "QSH_LOCATION_TEST_WEAR"

#ifndef UNUSED_VAR
#define UNUSED_VAR(var) ((void)(var));
#endif

#define SENSOR_NAME "location"

#define OPEN_REQUEST            0
#define LOCATION_START_REQUEST  1
#define LOCATION_STOP_REQUEST   2
#define DATA_START_REQUEST      3
#define DATA_STOP_REQUEST       4
#define QUIT_REQUEST            5
#define TC1_REQUEST             6
#define TC1X100_REQUEST         7
#define TC2_REQUEST             8
#define TC3_REQUEST             9
#define TC4_REQUEST             10
#define TC5_REQUEST             11
#define TC6_REQUEST             12
#define TC7_REQUEST             13
#define TCALL_REQUEST           14
#define BUFFERSIZE 50

#define NO_OF_RETRIES 5

#define TC_DEFAULT_ITERATIONS   5
#define TC_DEFAULT_TIMEOUT_SEC  60

/*=============================================================================
  Static Data
  ===========================================================================*/

static unique_ptr<ISession> myIsession = nullptr;
static suid mySuid;
static bool isInitialized = false;
static int locInProgress = 0;
static int measInProgress = 0;
static uint32_t sAckCount = 0;
static void suid_cb(const std::string& dataType, const std::vector<suid>& suids);
static LocIsession lookup(suid_cb);

// Timer related
pid_t pid;
int signum;
struct timespec timeout;
sigset_t newmask;
siginfo_t info;
bool bVerboseMode = true;

//pdr mode related
static qsh_location_pdr_mode g_pdr_mode = QSH_LOCATION_PDR_MODE_CASUAL;
// Session‑mode handling
static qsh_location_session_mode g_session_mode = QSH_LOCATION_SESSION_MODE_NORMAL;
// Max measurement count
static uint32_t g_max_meas_count = 0;

#define GNSS_MAX_MEASUREMENT  128

typedef struct {
    int32_t sv_id;
    qsh_location_constellation_type constellation_type;
    int64_t time_offset;
    uint32_t state;
    int64_t received_sv_time;
    int64_t received_sv_time_uncertainty;
    float c_n0;
    float pseudorange_rate;
    float pseudorange_rate_uncertainty;
    bool has_carrier_phase;
    double carrier_phase;
    bool has_carrier_phase_uncertainty;
    float carrier_phase_uncertainty;
    bool has_cycle_slip_count;
    uint32_t cycle_slip_count;
    bool has_multipath_indicator;
    qsh_location_multipath_indicator multipath_indicator;
    bool has_snr;
    float snr;
    bool has_carrier_frequency;
    float carrier_frequency;
} qsh_measurements;

typedef struct {
    int64_t time;
    bool has_time_uncertainty;
    float time_uncertainty;
    bool has_full_bias;
    int64_t full_bias;
    bool has_bias;
    float bias;
    bool has_bias_uncertainty;
    float bias_uncertainty;
    bool has_drift;
    float drift;
    bool has_drift_uncertainty;
    float drift_uncertainty;
    bool has_hw_clock_discontinuity_count;
    uint32_t hw_clock_discontinuity_count;
} qsh_clock;

typedef struct {
    uint32_t numberOfMeasurements;
    qsh_clock clock;
    qsh_measurements measurements[GNSS_MAX_MEASUREMENT];
} qsh_location_meas_and_clk;

qsh_location_meas_and_clk allMeasAndClk;

static uint32_t sMeasIndex = 0;

// Define the enum for qshLocationStatus
typedef enum {
    SERVICE_UNKNOWN = 0,
    SERVICE_AVAILABLE = 1,
    SERVICE_UNAVAILABLE = 2,
} qshLocationStatus;

// Define a variable of type qshLocationStatus
static qshLocationStatus locServiceStatus = SERVICE_UNKNOWN;
static volatile bool gMenuRefreshNeeded = true;

// Flag used to stop a running CLI session
static volatile sig_atomic_t g_stop_flag = 0;
static void sigint_handler(int) { g_stop_flag = 1; }

// Flags set by event_cb to unblock TC4/TC5/TC6 wait loops
static volatile sig_atomic_t g_position_event_received = 0;
static volatile sig_atomic_t g_meas_epoch_received = 0;
// Last OPEN ACK fields captured for TC6 validation
static uint32_t g_last_ack_error        = 0;
static uint32_t g_last_ack_command      = 0;
static uint32_t g_last_ack_version      = 0;
static uint32_t g_last_ack_capabilities = 0;

/*=============================================================================
  Static Function Definitions
  ===========================================================================*/

static void send_open_req();
static void send_close_req();
static void send_update_req(bool start,
                            qsh_location_request request, uint32_t interval);
static bool executeTC1();
static bool executeTC2(int iterations, int timeoutSec);
static bool executeTC3(int iterations, int timeoutSec, uint32_t rate);
static bool executeTC4(int timeoutSec, uint32_t rate);
static bool executeTC5(int timeoutSec, uint32_t rate);
static bool executeTC6(int timeoutSec);
static bool executeTC7(int timeoutSec, uint32_t rate);
static bool executeAllTC(int timeoutSec, uint32_t rate, int iterations, bool skipE2E);
static int wait_for_input_or_timeout();
static void print_timestamp(const char* context);

// Function to print the menu based on locServiceStatus
static void print_timestamp(const char* context) {
    time_t now = time(nullptr);
    struct tm localTm;
    char timeBuf[64] = {0};

    localtime_r(&now, &localTm);
    strftime(timeBuf, sizeof(timeBuf), "%Y-%m-%d %H:%M:%S", &localTm);
    printf("\n[%s] %s\n", timeBuf, context);
}

static void printMenu() {
    print_timestamp("Printing menu");
    switch (locServiceStatus) {
        case SERVICE_UNKNOWN:
        case SERVICE_AVAILABLE:
            printf("\n\n"
                   "0: open (Driver OPEN)\n"
                   "1: start/stop location test (Driver UPDATE)\n"
                   "2: start/stop measurement test (Driver UPDATE)\n"
                   "3: start location test (Driver UPDATE)\n"
                   "4: stop location test (Driver UPDATE)\n"
                   "5: start measurement test (Driver UPDATE)\n"
                   "6: stop measurement test (Driver UPDATE)\n"
                   "7: turn on/off screen output\n"
                   "--- Test Cases ---\n"
                   "8:  TC1  - two concurrent clients (12 ACKs expected)\n"
                   "9:  TC1  - 100 times / or failure\n"
                   "10: TC2  - repeated open/close cycling\n"
                   "11: TC3  - start/stop cycling within session\n"
                   "12: TC4  - wait for first position fix (E2E)\n"
                   "13: TC5  - wait for first meas epoch (E2E)\n"
                   "14: TC6  - capabilities + version check on OPEN ACK\n"
                   "15: TC7  - request type switch (POSITION -> MEAS)\n"
                   "16: TCALL - run all TCs in sequence + consolidated report\n"
                   "q: quit\n"
                   "\nEnter Command:");
            break;
        case SERVICE_UNAVAILABLE:
            printf("\n\n"
                   "qsh location sensor is unavailable!\n"
                   "q: quit\n");
            break;
        default:
            break;
    }
}

static const char* event_cb_msg_string(uint32_t message_id) {
    switch (message_id) {
    case 128:
        return "SNS_STD_MSGID_SNS_STD_ATTR_EVENT";
    case 130:
        return "SNS_STD_MSGID_SNS_STD_ERROR_EVENT";
    case 512:
        return "QSH_LOCATION_MSGID_QSH_LOCATION_OPEN";
    case 513:
        return "QSH_LOCATION_MSGID_QSH_LOCATION_CLOSE";
    case 514:
        return "QSH_LOCATION_MSGID_QSH_LOCATION_UPDATE";
    case 768:
        return "QSH_LOCATION_MSGID_QSH_LOCATION_ACK";
    case 1024:
        return "QSH_LOCATION_MSGID_QSH_LOCATION_POSITION_EVENT";
    case 1025:
        return "QSH_LOCATION_MSGID_QSH_LOCATION_MEAS_AND_CLK_EVENT";
    case 1026:
        return "QSH_LOCATION_MSGID_QSH_LOCATION_ENGINE_STATE_EVENT";
    default:
        return "unsupprted MSGID";
    }
}

static void consume_meas_and_clk() {
    uint32_t i;

    if (bVerboseMode) {
        for (i = 0; i < allMeasAndClk.numberOfMeasurements; i++) {
            printf("meas[%d] sv=%d cs=%d to=%" PRId64" st=0x%X rt=%" PRId64" ru=%" PRId64" cn=%.2f"
                " pr=%.2f pu=%.2f cf=%.2f cu=%.2f cs=%d mi=%d sn=%.2f fr=%.2f\n",
                i, allMeasAndClk.measurements[i].sv_id,
                allMeasAndClk.measurements[i].constellation_type,
                allMeasAndClk.measurements[i].time_offset, allMeasAndClk.measurements[i].state,
                allMeasAndClk.measurements[i].received_sv_time,
                allMeasAndClk.measurements[i].received_sv_time_uncertainty,
                allMeasAndClk.measurements[i].c_n0, allMeasAndClk.measurements[i].pseudorange_rate,
                allMeasAndClk.measurements[i].pseudorange_rate_uncertainty,
                allMeasAndClk.measurements[i].carrier_phase,
                allMeasAndClk.measurements[i].carrier_phase_uncertainty,
                allMeasAndClk.measurements[i].cycle_slip_count,
                allMeasAndClk.measurements[i].multipath_indicator,
                allMeasAndClk.measurements[i].snr,
                allMeasAndClk.measurements[i].carrier_frequency);
        }
    }
    LOC_LOGd("clock: t=0x%" PRIx64" tu=%.2f fb=%" PRId64" b=%.2f bu=%.2f d=%.2f du=%.2f hd=%d",
             allMeasAndClk.clock.time, allMeasAndClk.clock.time_uncertainty,
             allMeasAndClk.clock.full_bias, allMeasAndClk.clock.bias,
             allMeasAndClk.clock.bias_uncertainty, allMeasAndClk.clock.drift,
             allMeasAndClk.clock.drift_uncertainty,
             allMeasAndClk.clock.hw_clock_discontinuity_count);

    for (i = 0; i < allMeasAndClk.numberOfMeasurements; i++) {
        LOC_LOGd("meas[%d] sv=%d cs=%d to=%" PRId64" st=0x%X rt=%" PRId64" ru=%" PRId64" cn=%.2f"
                 " pr=%.2f pu=%.2f cf=%.2f cu=%.2f cs=%d mi=%d sn=%.2f fr=%.2f",
                 i, allMeasAndClk.measurements[i].sv_id,
                 allMeasAndClk.measurements[i].constellation_type,
                 allMeasAndClk.measurements[i].time_offset, allMeasAndClk.measurements[i].state,
                 allMeasAndClk.measurements[i].received_sv_time,
                 allMeasAndClk.measurements[i].received_sv_time_uncertainty,
                 allMeasAndClk.measurements[i].c_n0,
                 allMeasAndClk.measurements[i].pseudorange_rate,
                 allMeasAndClk.measurements[i].pseudorange_rate_uncertainty,
                 allMeasAndClk.measurements[i].carrier_phase,
                 allMeasAndClk.measurements[i].carrier_phase_uncertainty,
                 allMeasAndClk.measurements[i].cycle_slip_count,
                 allMeasAndClk.measurements[i].multipath_indicator,
                 allMeasAndClk.measurements[i].snr,
                 allMeasAndClk.measurements[i].carrier_frequency);
    }
}

static void parse_meas_and_clk(qsh_location_meas_and_clk_event* pMeasClkEvent) {
    uint32_t idx, tempIndex, tempSize, tempNoOfMeas;
    static uint32_t measRecvdForThisEpoch;
    qsh_location_measurement tempMeas;
    qsh_location_clock tempClock;

    tempIndex = pMeasClkEvent->measurement_index();
    tempSize = pMeasClkEvent->measurements_size();
    tempNoOfMeas = pMeasClkEvent->number_of_measurements();

    // The actual number of measurements will be as per user request
    if (g_max_meas_count > 0 && tempNoOfMeas > g_max_meas_count) {
        tempNoOfMeas = g_max_meas_count;
    }

    if (tempIndex == 1) {
        measRecvdForThisEpoch = tempSize;
    } else {
        measRecvdForThisEpoch += tempSize;
    }

    if (measRecvdForThisEpoch > tempNoOfMeas) {
        measRecvdForThisEpoch = tempNoOfMeas;
    }

    printf("Received location meas and clock event: "
            "measSizeInThisEvent=%d noOfMeasRecvd=%d/%d totalMeas %d idx=%d\n",
                tempSize, measRecvdForThisEpoch, tempNoOfMeas,
                pMeasClkEvent->number_of_measurements(), tempIndex);

    if (1 == tempIndex) {
        memset(allMeasAndClk.measurements, 0,
               GNSS_MAX_MEASUREMENT*sizeof(qsh_measurements));
        allMeasAndClk.numberOfMeasurements = tempNoOfMeas;
        tempClock = pMeasClkEvent->clock();
        // get the clock information
        allMeasAndClk.clock.time = tempClock.time();
        allMeasAndClk.clock.has_time_uncertainty = tempClock.has_time_uncertainty();
        allMeasAndClk.clock.time_uncertainty = tempClock.time_uncertainty();
        allMeasAndClk.clock.has_full_bias = tempClock.has_full_bias();
        allMeasAndClk.clock.full_bias = tempClock.full_bias();
        allMeasAndClk.clock.has_bias = tempClock.has_bias();
        allMeasAndClk.clock.bias = tempClock.bias();
        allMeasAndClk.clock.has_bias_uncertainty = tempClock.has_bias_uncertainty();
        allMeasAndClk.clock.bias_uncertainty = tempClock.bias_uncertainty();
        allMeasAndClk.clock.has_drift = tempClock.has_drift();
        allMeasAndClk.clock.drift = tempClock.drift();
        allMeasAndClk.clock.has_drift_uncertainty = tempClock.has_drift_uncertainty();
        allMeasAndClk.clock.drift_uncertainty = tempClock.drift_uncertainty();
        allMeasAndClk.clock.has_hw_clock_discontinuity_count =
                tempClock.has_hw_clock_discontinuity_count();
        allMeasAndClk.clock.hw_clock_discontinuity_count =
                tempClock.hw_clock_discontinuity_count();
        sMeasIndex = 0;
    }

    for (idx = 0; idx < tempSize; idx++) {
        tempMeas  = pMeasClkEvent->measurements(idx);
        allMeasAndClk.measurements[sMeasIndex + idx].sv_id = tempMeas.sv_id();
        allMeasAndClk.measurements[sMeasIndex + idx].constellation_type =
                tempMeas.constellation_type();
        allMeasAndClk.measurements[sMeasIndex + idx].time_offset = tempMeas.time_offset();
        allMeasAndClk.measurements[sMeasIndex + idx].state = tempMeas.state();
        allMeasAndClk.measurements[sMeasIndex + idx].received_sv_time = tempMeas.received_sv_time();
        allMeasAndClk.measurements[sMeasIndex + idx].received_sv_time_uncertainty =
                tempMeas.received_sv_time_uncertainty();
        allMeasAndClk.measurements[sMeasIndex + idx].c_n0 = tempMeas.c_n0();
        allMeasAndClk.measurements[sMeasIndex + idx].pseudorange_rate = tempMeas.pseudorange_rate();
        allMeasAndClk.measurements[sMeasIndex + idx].pseudorange_rate_uncertainty =
                tempMeas.pseudorange_rate_uncertainty();
        allMeasAndClk.measurements[sMeasIndex + idx].has_carrier_phase =
                tempMeas.has_carrier_phase();
        allMeasAndClk.measurements[sMeasIndex + idx].carrier_phase = tempMeas.carrier_phase();
        allMeasAndClk.measurements[sMeasIndex + idx].has_carrier_phase_uncertainty =
                tempMeas.has_carrier_phase_uncertainty();
        allMeasAndClk.measurements[sMeasIndex + idx].carrier_phase_uncertainty =
                tempMeas.carrier_phase_uncertainty();
        allMeasAndClk.measurements[sMeasIndex + idx].has_cycle_slip_count =
                tempMeas.has_cycle_slip_count();
        allMeasAndClk.measurements[sMeasIndex + idx].cycle_slip_count = tempMeas.cycle_slip_count();
        allMeasAndClk.measurements[sMeasIndex + idx].has_multipath_indicator =
                tempMeas.has_multipath_indicator();
        allMeasAndClk.measurements[sMeasIndex + idx].multipath_indicator =
                tempMeas.multipath_indicator();
        allMeasAndClk.measurements[sMeasIndex + idx].has_snr = tempMeas.has_snr();
        allMeasAndClk.measurements[sMeasIndex + idx].snr = tempMeas.snr();
        allMeasAndClk.measurements[sMeasIndex + idx].has_carrier_frequency =
                tempMeas.has_carrier_frequency();
        allMeasAndClk.measurements[sMeasIndex + idx].carrier_frequency =
                tempMeas.carrier_frequency();
    }
    sMeasIndex += tempSize;

    if (bVerboseMode) {
        printf("clock: t=0x%" PRIx64" tu=%.2f fb=%" PRId64" b=%.2f bu=%.2f d=%.2f du=%.2f hd=%d\n",
            allMeasAndClk.clock.time, allMeasAndClk.clock.time_uncertainty,
            allMeasAndClk.clock.full_bias, allMeasAndClk.clock.bias,
            allMeasAndClk.clock.bias_uncertainty, allMeasAndClk.clock.drift,
            allMeasAndClk.clock.drift_uncertainty,
            allMeasAndClk.clock.hw_clock_discontinuity_count);
    }

    if (measRecvdForThisEpoch >= tempNoOfMeas) {
        consume_meas_and_clk();
        g_meas_epoch_received = 1;
    }
}

/**
 * Event callback function, as registered with ssc_interface.
 */
static void event_cb(const uint8_t *data, size_t size, uint64_t ts) {
    sns_client_event_msg pb_event_msg;
    UNUSED_VAR(ts);

    union sigval sig_value;

    LOC_LOGd("Received sns_client_event_msg with length %zu", size);

    if (nullptr == data) {
        LOC_LOGe("data is nullptr!");
        return;
    }

    sig_value.sival_int = 1;

    pb_event_msg.ParseFromArray(data, size);
    for (int i = 0; i < pb_event_msg.events_size(); i++) {
        const sns_client_event_msg_sns_client_event &pb_event= pb_event_msg.events(i);
        LOC_LOGd("Event[%i] %s, ts=%llu", i, event_cb_msg_string(pb_event.msg_id()),
                 (unsigned long long)pb_event.timestamp());
        printf("\nReceived %s %s\n", event_cb_msg_string(pb_event.msg_id()), SENSOR_NAME);

        if (SNS_STD_MSGID_SNS_STD_ERROR_EVENT == pb_event.msg_id()) {
            sns_std_error_event error;
            error.ParseFromString(pb_event.payload());

            if (error.error() == SNS_STD_ERROR_INVALID_STATE) {
                LOC_LOGd("SNS_STD_ERROR_INVALID_STATE, %s is offline", SENSOR_NAME);
                printf("SNS_STD_ERROR_INVALID_STATE, %s is offline", SENSOR_NAME);
                // clean up myIsession
                if (myIsession) {
                    myIsession->close();
                    myIsession = nullptr;
                }
            } else if (error.error() == SNS_STD_ERROR_NOT_AVAILABLE) {
                // Subsystem recovery case
                LOC_LOGd("SNS_STD_ERROR_NOT_AVAILABLE), %s SSR", SENSOR_NAME);
                printf("SNS_STD_ERROR_NOT_AVAILABLE), %s recovery", SENSOR_NAME);
            } else {
                LOC_LOGe("Received error event %i", error.error());
                printf("Received error event %i\n", error.error());
            }
        } else if (SNS_STD_MSGID_SNS_STD_ATTR_EVENT == pb_event.msg_id()) {
            sns_std_attr_event attr_event;
            int32_t attr_id;

            attr_event.ParseFromString(pb_event.payload());
            attr_id = attr_event.attributes(0).attr_id();
            LOC_LOGd("Received attr_event attr_id %d", attr_id);
        } else if (QSH_LOCATION_MSGID_QSH_LOCATION_ACK == pb_event.msg_id()) {
            qsh_location_ack ack;
            ack.ParseFromString(pb_event.payload());

            LOC_LOGd("Received location ack err=%d cmd=%d "
                     "version=0x%X capabilities=0x%X",
                     ack.error(), ack.command(),
                     ack.version(), ack.capabilities());
            sAckCount++;
            g_last_ack_error        = ack.error();
            g_last_ack_command      = ack.command();
            g_last_ack_version      = ack.version();
            g_last_ack_capabilities = ack.capabilities();
            printf("\n"
                   "================ TC1_ACK_EVENT ================\n"
                   "ACK_INDEX=%u CMD=%d ERR=%d VERSION=0x%X CAPS=0x%X\n"
                   "===============================================\n",
                   sAckCount, ack.command(), ack.error(),
                   ack.version(), ack.capabilities());
            sigqueue(pid, signum, sig_value);

        } else if (QSH_LOCATION_MSGID_QSH_LOCATION_POSITION_EVENT == pb_event.msg_id()) {
            qsh_location_position_event posEvent;
            posEvent.ParseFromString(pb_event.payload());

            if (bVerboseMode) {
                printf("Received position event\n");
                printf("session status=%d clock: t=%" PRIu64" lat=%d lon=%d alt=%.2f "
                       "altWrtMeanSeaLevel=%.2f hacc=%.2f vacc=%.2f sp=%.2f "
                       "sacc=%.2f b=%.2f bacc=%.2f ci=%.2f "
                       "pDop = %.2f, hDop = %.2f, vDop = %.2f\n",
                       posEvent.session_status(),
                       posEvent.timestamp(),
                       posEvent.latitude(),
                       posEvent.longitude(),
                       posEvent.altitude(),
                       posEvent.altitudewrtmeansealevel(),
                       posEvent.horizontal_accuracy(),
                       posEvent.vertical_accuracy(),
                       posEvent.speed(),
                       posEvent.speed_accuracy(),
                       posEvent.bearing(),
                       posEvent.bearing_accuracy(),
                       posEvent.conformity_index(),
                       posEvent.pdop(),
                       posEvent.hdop(),
                       posEvent.vdop());

                printf("SV used count = %u\n", posEvent.sv_used_count());

                std::map<int, std::vector<int>> sv_by_constellation;
                for (uint32_t i = 0; i < posEvent.sv_used_count(); ++i) {
                    const qsh_location_sv_used& sv = posEvent.sv_used(i);
                    sv_by_constellation[sv.constellation_type()].push_back(sv.sv_id());
                }
                for (const auto& entry : sv_by_constellation) {
                    printf("Constellation %d (count=%zu): sv_ids=",
                        entry.first, entry.second.size());
                    for (size_t j = 0; j < entry.second.size(); ++j) {
                        printf("%d", entry.second[j]);
                        if (j + 1 < entry.second.size()) printf(" ");
                    }
                    printf("\n");
                }
            }
            LOC_LOGd("timestamp=%" PRIu64" latitude=%d",
                     posEvent.timestamp(),
                     posEvent.latitude());
            LOC_LOGd("longitude=%d altitude=%f altitudeWrtMeanSeaLevel=%f",
                     posEvent.longitude(),
                     posEvent.altitude(),
                     posEvent.altitudewrtmeansealevel());
            LOC_LOGd("horizontal_accuracy=%f vertical_accuracy=%f",
                     posEvent.horizontal_accuracy(),
                     posEvent.vertical_accuracy());
            LOC_LOGd("speed=%f speed_accuracy=%f",
                     posEvent.speed(),
                     posEvent.speed_accuracy());
            LOC_LOGd("bearing=%f bearing_accuracy=%f",
                     posEvent.bearing(),
                     posEvent.bearing_accuracy());
            LOC_LOGd("conformity_index=%f", posEvent.conformity_index());
            LOC_LOGd("session_status=%d", posEvent.session_status());
            LOC_LOGd("PDOP = %.2f, HDOP = %.2f, VDOP = %.2f\n",
                        posEvent.pdop(), posEvent.hdop(), posEvent.vdop());
            LOC_LOGd("SV used count = %u\n", posEvent.sv_used_count());

            for (int i = 0; i < posEvent.sv_used_size(); ++i) {
                const qsh_location_sv_used& sv = posEvent.sv_used(i);
                LOC_LOGd("SV[%d]: id=%d, constellation=%d\n",
                    i, sv.sv_id(), sv.constellation_type());
            }
            g_position_event_received = 1;
        } else if (QSH_LOCATION_MSGID_QSH_LOCATION_MEAS_AND_CLK_EVENT == pb_event.msg_id()) {
            qsh_location_meas_and_clk_event measClkEvent;
            measClkEvent.ParseFromString(pb_event.payload());
            parse_meas_and_clk(&measClkEvent);
        } else if (QSH_LOCATION_MSGID_QSH_LOCATION_ENGINE_STATE_EVENT == pb_event.msg_id()) {
            qsh_location_engine_state_event engStateEvent;
            engStateEvent.ParseFromString(pb_event.payload());

            if (bVerboseMode) {
                printf("Received engine state event\n");
                printf("engine state = %d\n",
                       engStateEvent.engine_state());
            }
            LOC_LOGd("Received engine state event, eng state = %d",
                     engStateEvent.engine_state());
        } else {
            LOC_LOGe("Unsupprted message ID: %d", pb_event.msg_id());
        }
    }
}

/**
* Send an location open request for the specified SUID.
*/
static void send_open_req() {
    string pb_req_msg_encoded;
    string location_open_encoded;
    sns_client_request_msg pb_req_msg;
    qsh_location_open location_open;

    LOC_LOGd("Send location open request");

    if (nullptr == myIsession) {
        LOC_LOGe("myIsession is nullptr!");
        return;
    }

    location_open.set_version(0x01000000);
    location_open.SerializeToString(&location_open_encoded);

    pb_req_msg.set_msg_id(QSH_LOCATION_MSGID_QSH_LOCATION_OPEN);
    sns_std_request* pStdReq = pb_req_msg.mutable_request();
    if (pStdReq) {
        pStdReq->set_payload(location_open_encoded);
    } else {
        LOC_LOGe("mutable_request failed!");
        return;
    }
    sns_std_suid* pStdSuid = pb_req_msg.mutable_suid();
    if (pStdSuid) {
        pStdSuid->set_suid_high(mySuid.high);
        pStdSuid->set_suid_low(mySuid.low);
    } else {
        pb_req_msg.clear_request();
        LOC_LOGe("mutable_suid failed!");
        return;
    }
    sns_client_request_msg_suspend_config* pSuspendCfg = pb_req_msg.mutable_susp_config();
    if (pSuspendCfg) {
        pSuspendCfg->set_delivery_type(SNS_CLIENT_DELIVERY_WAKEUP);
        pSuspendCfg->set_client_proc_type(SNS_STD_CLIENT_PROCESSOR_APSS);
    } else {
        pb_req_msg.clear_request();
        pb_req_msg.clear_suid();
        LOC_LOGe("mutable_susp_config failed!");
        return;
    }

    pb_req_msg.set_client_tech(SNS_TECH_LOCATION);
    pb_req_msg.SerializeToString(&pb_req_msg_encoded);
    myIsession->sendRequest(mySuid, pb_req_msg_encoded);
    pb_req_msg.clear_request();
    pb_req_msg.clear_suid();
    pb_req_msg.clear_susp_config();
}

/**
* Send an location close request for the specified SUID.
*/
static void send_close_req() {
    string pb_req_msg_encoded;
    sns_client_request_msg pb_req_msg;

    LOC_LOGd("Send location close request");

    if (nullptr == myIsession) {
        LOC_LOGe("myIsession is nullptr!");
        return;
    }

    pb_req_msg.set_msg_id(QSH_LOCATION_MSGID_QSH_LOCATION_CLOSE);
    sns_std_request* pStdReq = pb_req_msg.mutable_request();
    if (pStdReq) {
        pStdReq->clear_payload();
    } else {
        LOC_LOGe("mutable_request failed!");
        return;
    }
    sns_std_suid* pStdSuid = pb_req_msg.mutable_suid();
    if (pStdSuid) {
        pStdSuid->set_suid_high(mySuid.high);
        pStdSuid->set_suid_low(mySuid.low);
    } else {
        pb_req_msg.clear_request();
        LOC_LOGe("mutable_suid failed!");
        return;
    }
    sns_client_request_msg_suspend_config* pSuspendCfg = pb_req_msg.mutable_susp_config();
    if (pSuspendCfg) {
        pSuspendCfg->set_delivery_type(SNS_CLIENT_DELIVERY_WAKEUP);
        pSuspendCfg->set_client_proc_type(SNS_STD_CLIENT_PROCESSOR_APSS);
    } else {
        pb_req_msg.clear_request();
        pb_req_msg.clear_suid();
        LOC_LOGe("mutable_susp_config failed!");
        return;
    }

    pb_req_msg.set_client_tech(SNS_TECH_LOCATION);
    pb_req_msg.SerializeToString(&pb_req_msg_encoded);
    myIsession->sendRequest(mySuid, pb_req_msg_encoded);
    pb_req_msg.clear_request();
    pb_req_msg.clear_suid();
    pb_req_msg.clear_susp_config();
}

/**
* Send an location update request for the specified SUID.
*/
static void send_update_req(bool start,
                            qsh_location_request request, uint32_t interval) {
    string pb_req_msg_encoded;
    string location_update_encoded;
    sns_client_request_msg pb_req_msg;
    qsh_location_update location_update;

    LOC_LOGd("Send location update request");

    if (nullptr == myIsession) {
        LOC_LOGe("myIsession is nullptr!");
        return;
    }

    location_update.set_start(start);
    location_update.set_location_request(request);
    location_update.set_interval(interval);
    printf("Setting pdr mode to %d", g_pdr_mode);
    location_update.set_pdrmode(g_pdr_mode);
    printf("Setting session mode to %d", g_session_mode);
    location_update.set_sessionmode(g_session_mode);
    if (g_max_meas_count > 0) {
        printf("Setting max meas count to %d", g_max_meas_count);
        location_update.set_maxmeascount(g_max_meas_count);
    }

    location_update.SerializeToString(&location_update_encoded);

    pb_req_msg.set_msg_id(QSH_LOCATION_MSGID_QSH_LOCATION_UPDATE);
    sns_std_request* pStdReq = pb_req_msg.mutable_request();
    if (pStdReq) {
        pStdReq->set_payload(location_update_encoded);
    } else {
        LOC_LOGe("mutable_request failed!");
        return;
    }
    sns_std_suid* pStdSuid = pb_req_msg.mutable_suid();
    if (pStdSuid) {
        pStdSuid->set_suid_high(mySuid.high);
        pStdSuid->set_suid_low(mySuid.low);
    } else {
        pb_req_msg.clear_request();
        LOC_LOGe("mutable_suid failed!");
        return;
    }
    sns_client_request_msg_suspend_config* pSuspendCfg = pb_req_msg.mutable_susp_config();
    if (pSuspendCfg) {
        pSuspendCfg->set_delivery_type(SNS_CLIENT_DELIVERY_WAKEUP);
        pSuspendCfg->set_client_proc_type(SNS_STD_CLIENT_PROCESSOR_APSS);
    } else {
        pb_req_msg.clear_request();
        pb_req_msg.clear_suid();
        LOC_LOGe("mutable_susp_config failed!");
        return;
    }

    pb_req_msg.set_client_tech(SNS_TECH_LOCATION);
    pb_req_msg.SerializeToString(&pb_req_msg_encoded);
    myIsession->sendRequest(mySuid, pb_req_msg_encoded);
    pb_req_msg.clear_request();
    pb_req_msg.clear_suid();
    pb_req_msg.clear_susp_config();
}

/**
 * SUID callback as registered with LocIsession.
*/
static void suid_cb(const std::string& dataType, const std::vector<suid>& suids) {
    LOC_LOGd("Received SUID event with length %zu", suids.size());
    print_timestamp("Received suid_cb");
    qshLocationStatus prevStatus = locServiceStatus;

    if (suids.size() > 0) {
        mySuid = suids[0];
        // create myIsession to send QSH_LOCATION_MSGs
        unique_ptr<sessionFactory> factory = make_unique<sessionFactory>();
        if (nullptr == factory){
            printf("failed to create factory instance");
            exit(-1);
        }

        myIsession = unique_ptr<ISession>(factory->getSession());
        if (nullptr == myIsession){
            printf("failed to create session for attribute query");
            exit(-1);
        }

        // open the myIsession session
        int ret = myIsession->open();
        if (-1 == ret){
            printf("failed to open ISession for attribute query");
            return;
        }
        ISession::errorCallBack error_cb =[](ISession::error error) {
            LOC_LOGe("error occurred: %d!", error);
            printf("ADSP SSR occured ");
            if (error == com::quic::sensinghub::session::V1_0::ISession::RESET) {
                printf("\nPress ENTER to show the menu\n");
                isInitialized = false;
                locInProgress = 0;
                measInProgress = 0;
            }
        };
        // set event_cb for the myIsession for mySuid
        ret = myIsession->setCallBacks(mySuid, nullptr, error_cb, event_cb);
        if (0 == ret) {
            LOC_LOGd("Request attributes for - suid_low=%" PRIu64 " suid_high=%" PRIu64 "\n",
                    mySuid.low, mySuid.high);
            lookup.getAttributes(myIsession, mySuid);
            locServiceStatus = SERVICE_AVAILABLE;
        } else {
            LOC_LOGe("set event CallBacks failed");
            locServiceStatus = SERVICE_UNAVAILABLE;
        }
    } else {
        LOC_LOGe("%s sensor is not available", SENSOR_NAME);
        locServiceStatus = SERVICE_UNAVAILABLE;
    }
    if (prevStatus != locServiceStatus && prevStatus != SERVICE_UNKNOWN) {
        if (SERVICE_UNAVAILABLE == locServiceStatus) {
            printf("\n%s sensor is not available", SENSOR_NAME);
            isInitialized = false;
            locInProgress = 0;
            measInProgress = 0;
        }
        if (SERVICE_AVAILABLE == locServiceStatus) {
            printf("\n%s sensor is available", SENSOR_NAME);
        }
    }
    gMenuRefreshNeeded = true;
}

static int wait_for_input_or_timeout() {
    fd_set readfds;
    struct timeval tv;

    FD_ZERO(&readfds);
    FD_SET(STDIN_FILENO, &readfds);
    tv.tv_sec = 1;
    tv.tv_usec = 0;

    return select(STDIN_FILENO + 1, &readfds, nullptr, nullptr, &tv);
}

int wait_for_ack(uint8_t request) {
    int ret = -1;
    sigset_t oldmask;

    pthread_sigmask(SIG_BLOCK, &newmask, &oldmask);
    LOC_LOGd("Wait for ack request=%d pid=%d", request, pid);
    while (true) {
        ret = sigtimedwait(&newmask, &info, &timeout);
        if (-1 == ret) {
            LOC_LOGw("Timeout waiting for ack errno=%d", errno);
            if (EAGAIN == errno) {
                break;
            }
            else if (EINTR == errno) {
                continue;
            }
            LOC_LOGw("Timeout waiting for ack errno=%d", errno);
            break;
        }
        if (signum == info.si_signo) {
            LOC_LOGd("Got signal from ACK");
            break;
        }
    }
    pthread_sigmask(SIG_SETMASK, &oldmask, NULL);
    return ret;
}

int test_loc_start(uint32_t request, uint32_t rate) {
    int ret = -1;
    int retries;

    LOC_LOGd("test_loc_start");
    if (locServiceStatus != SERVICE_AVAILABLE) {
        LOC_LOGd("No action for locServiceStatus %d", locServiceStatus);
        return 0;
    }

    if (!isInitialized) {
        for (retries = 0; retries < NO_OF_RETRIES; retries++) {
            send_open_req();
            ret = wait_for_ack(OPEN_REQUEST);
            if (-1 != ret) {
                break;
            }
        }
        if (-1 == ret) {
            LOC_LOGw("Did not receive ACK for OPEN_REQUEST after %d tries! Give up!",
                     NO_OF_RETRIES);
            goto bail;
        }
        isInitialized = true;
    }

    switch (request) {
    case OPEN_REQUEST:
        // Only initialization required, done above.
        break;

    case LOCATION_START_REQUEST:
        LOC_LOGd("Start Location");

        for (retries = 0; retries < NO_OF_RETRIES; retries++) {
            send_update_req(true, QSH_LOCATION_POSITION_REQUEST, rate);
            ret = wait_for_ack(request);
            if (-1 != ret) {
                break;
            }
        }
        if (-1 == ret) {
            LOC_LOGw("Did not receive ACK for LOCATION_START_REQUEST after %d tries! Give up!",
                     NO_OF_RETRIES);
            goto bail;
        }
        break;
    case LOCATION_STOP_REQUEST:
        LOC_LOGd("Stop Location");

        for (retries = 0; retries < NO_OF_RETRIES; retries++) {
            send_update_req(false, QSH_LOCATION_POSITION_REQUEST, rate);
            ret = wait_for_ack(request);
            if (-1 != ret) {
                break;
            }
        }
        if (-1 == ret) {
            LOC_LOGw("Did not receive ACK for LOCATION_STOP_REQUEST after %d tries! Give up!",
                     NO_OF_RETRIES);
            goto bail;
        }
        break;
    case DATA_START_REQUEST:
        LOC_LOGd("Start meas and clk");

        for (retries = 0; retries < NO_OF_RETRIES; retries++) {
            send_update_req(true, QSH_LOCATION_MEAS_AND_CLK_REQUEST, rate);
            ret = wait_for_ack(request);
            if (-1 != ret) {
                break;
            }
        }
        if (-1 == ret) {
            LOC_LOGw("Did not receive ACK for DATA_START_REQUEST after %d tries! Give up!",
                     NO_OF_RETRIES);
            goto bail;
        }
        break;
    case DATA_STOP_REQUEST:
        LOC_LOGd("Stop meas and clk");

        for (retries = 0; retries < NO_OF_RETRIES; retries++) {
            send_update_req(false, QSH_LOCATION_MEAS_AND_CLK_REQUEST, rate);
            ret = wait_for_ack(request);
            if (-1 != ret) {
                break;
            }
        }
        if (-1 == ret) {
            LOC_LOGw("Did not receive ACK for DATA_STOP_REQUEST after %d tries! Give up!",
                     NO_OF_RETRIES);
            goto bail;
        }
        break;
    case QUIT_REQUEST:
        LOC_LOGd("Quit");

        for (retries = 0; retries < NO_OF_RETRIES; retries++) {
            send_close_req();
            ret = wait_for_ack(request);
            if (-1 != ret) {
                break;
            }
        }
        if (-1 == ret) {
            LOC_LOGw("Did not receive ACK for QUIT_REQUEST after %d tries! Give up!",
                     NO_OF_RETRIES);
        }
        goto bail;
        break;
    default:
        goto bail;
        break;
    }
    return 0;

bail:
    LOC_LOGd("Bye bye");
    if (-1 == ret) {
        send_close_req();
    }
    return ret;
}

// Helper to execute a test entry
static int executeTest(const std::vector<int>& values) {
    int ret = -1;

    int scenario = values[0];
    int rate = values[1];
    int duration = values[2];

    // Apply PDR and session mode only for non-TC scenarios (1–22).
    // TC scenarios (28–36) use their own parameter fields in values[1..4]
    // and must not have g_pdr_mode / g_session_mode overwritten from those slots.
    if (scenario <= 22 && values.size() >= 5) {
        int pdrMode = values[3];
        g_pdr_mode = (pdrMode == 1) ? QSH_LOCATION_PDR_MODE_CASUAL : QSH_LOCATION_PDR_MODE_FITNESS;
        int sessMode = values[4];
        switch (sessMode) {
            case 1: g_session_mode = QSH_LOCATION_SESSION_MODE_NORMAL; break;
            case 2: g_session_mode = QSH_LOCATION_SESSION_MODE_SWIM; break;
            case 3: g_session_mode = QSH_LOCATION_SESSION_MODE_STAMINA; break;
            case 4: g_session_mode = QSH_LOCATION_SESSION_MODE_ENDURANCE; break;
            default: g_session_mode = QSH_LOCATION_SESSION_MODE_NORMAL; break;
        }
    }

    if (scenario == 1) {
        ret = test_loc_start(LOCATION_START_REQUEST, rate);
        if (0 == ret) {
            printf("success - start location request\n");
            sleep(duration);
            ret = test_loc_start(LOCATION_STOP_REQUEST, rate);
            if (0 == ret) {
                printf("success - stop location request\n");
            } else {
                printf("failed - stop location request\n");
            }
        } else {
            printf("failed - start location request\n");
        }
    } else if (scenario == 2) {
        ret = test_loc_start(DATA_START_REQUEST, rate);
        if (0 == ret) {
            printf("success - start data request\n");
            sleep(duration);
            ret = test_loc_start(DATA_STOP_REQUEST, rate);
            if (0 == ret) {
                printf("success - stop data request\n");
            } else {
                printf("failed - stop data request\n");
            }
        } else {
            printf("failed - start data request\n");
        }
    } else if (scenario == 10) {
        printf("scenario 10: going to sleep for %d seconds \n", duration);
        sleep(duration);
    } else if (scenario == 11) {
        ret = test_loc_start(LOCATION_START_REQUEST, rate);
        if (0 == ret) {
            printf("scenario 11: success - start location request\n");
        } else {
            printf("scenario 11: failed - start location request\n");
        }
    } else if (scenario == 12) {
        ret = test_loc_start(LOCATION_STOP_REQUEST, rate);
        if (0 == ret) {
            printf("scenario 12: success - stop location request\n");
        } else {
            printf("scenario12: failed - stop location request\n");
        }
    } else if (scenario == 21) {
        ret = test_loc_start(DATA_START_REQUEST, rate);
        if (0 == ret) {
            printf("scenario 21: success - start data request\n");
        } else {
            printf("scenario 21: failed - start data request\n");
        }
    } else if (scenario == 22) {
        ret = test_loc_start(DATA_STOP_REQUEST, rate);
        if (0 == ret) {
            printf("scenario 22: success - stop data request\n");
        } else {
            printf("scenario 22: failed - stop data request\n");
        }
    } else if (scenario == 28) {
        // TC1: two concurrent clients
        ret = executeTC1() ? 0 : -1;
    } else if (scenario == 29) {
        // TC1x100: stress test, 100 iterations of TC1, stop on first failure
        bool tc1Pass = true;
        for (int i = 0; i < 100; ++i) {
            printf("\n"
                   "############################################################\n"
                   "################## TC1_REPEAT_%03d_OF_100 ##################\n"
                   "############################################################\n",
                   i + 1);
            tc1Pass = executeTC1();
            if (!tc1Pass) {
                printf("\n"
                       "############################################################\n"
                       "########### TC1_REPEAT_STOPPED_AT_ITERATION_%02d ###########\n"
                       "############################################################\n",
                       i + 1);
                break;
            }
        }
        ret = tc1Pass ? 0 : -1;
    } else if (scenario == 30) {
        // TC2: repeated open/close; values[1]=iterations, values[2]=timeout_sec
        int iters   = (values.size() >= 2 && values[1] > 0) ? values[1] : TC_DEFAULT_ITERATIONS;
        int timeout = (values.size() >= 3 && values[2] > 0) ? values[2] : TC_DEFAULT_TIMEOUT_SEC;
        ret = executeTC2(iters, timeout) ? 0 : -1;
    } else if (scenario == 31) {
        // TC3: start/stop cycling; values[1]=iterations, values[2]=timeout_sec,
        // rate from values[1] repurposed
        // File format: 31,<iterations>,<timeout_sec>,<pdrMode>,<sessionMode>
        int iters   = (values.size() >= 2 && values[1] > 0) ? values[1] : TC_DEFAULT_ITERATIONS;
        int timeout = (values.size() >= 3 && values[2] > 0) ? values[2] : TC_DEFAULT_TIMEOUT_SEC;
        ret = executeTC3(iters, timeout, 1000) ? 0 : -1;
    } else if (scenario == 32) {
        // TC4: wait for first fix; values[1]=timeout_sec, values[2]=rate_ms
        int timeout = (values.size() >= 2 && values[1] > 0) ? values[1] : TC_DEFAULT_TIMEOUT_SEC;
        uint32_t r  = (values.size() >= 3 && values[2] > 0) ? (uint32_t)values[2] : 1000;
        ret = executeTC4(timeout, r) ? 0 : -1;
    } else if (scenario == 33) {
        // TC5: wait for meas epoch; values[1]=timeout_sec, values[2]=rate_ms
        int timeout = (values.size() >= 2 && values[1] > 0) ? values[1] : TC_DEFAULT_TIMEOUT_SEC;
        uint32_t r  = (values.size() >= 3 && values[2] > 0) ? (uint32_t)values[2] : 1000;
        ret = executeTC5(timeout, r) ? 0 : -1;
    } else if (scenario == 34) {
        // TC6: capabilities check; values[1]=timeout_sec
        int timeout = (values.size() >= 2 && values[1] > 0) ? values[1] : TC_DEFAULT_TIMEOUT_SEC;
        ret = executeTC6(timeout) ? 0 : -1;
    } else if (scenario == 35) {
        // TC7: request type switch; values[1]=timeout_sec, values[2]=rate_ms
        int timeout = (values.size() >= 2 && values[1] > 0) ? values[1] : TC_DEFAULT_TIMEOUT_SEC;
        uint32_t r  = (values.size() >= 3 && values[2] > 0) ? (uint32_t)values[2] : 1000;
        ret = executeTC7(timeout, r) ? 0 : -1;
    } else if (scenario == 36) {
        // TCALL: universal suite; values[1]=timeout_sec, values[2]=rate_ms,
        //        values[3]=iterations, values[4]=skipE2E (0=no, 1=yes)
        int timeout   = (values.size() >= 2 && values[1] > 0) ? values[1] : TC_DEFAULT_TIMEOUT_SEC;
        uint32_t r    = (values.size() >= 3 && values[2] > 0) ? (uint32_t)values[2] : 1000;
        int iters     = (values.size() >= 4 && values[3] > 0) ? values[3] : TC_DEFAULT_ITERATIONS;
        bool skipE2E  = (values.size() >= 5 && values[4] == 1);
        ret = executeAllTC(timeout, r, iters, skipE2E) ? 0 : -1;
    }

    return ret;
}

static int loadReqFromFile(string inputKey) {
    FILE *gf_fp;
    char line[256];
    std::map<std::string, std::vector<int>> data;
    std::vector<std::string> order; // preserve file order
    int ret = -1;

    if ((gf_fp = fopen("/vendor/etc/qsh_location_test.txt", "r")) != NULL) {
        while (fgets(line, sizeof(line), gf_fp)) {
            char key[50];
            int val1, val2, val3, val4, val5;

            //   File format:
            //   key = case,rate,duration,pdrMode,sessionMode
            //   pdrMode: 1 = CASUAL, 2 = FITNESS
            //   sessionMode: 1 = NORMAL, 2 = SWIM, 3 = STAMINA (deprecated), 4 = ENDURANCE
            if (sscanf(line, "%49s = %d,%d,%d,%d,%d", key, &val1, &val2, &val3, &val4, &val5) == 6){
                std::string skey(key);
                data[skey] = {val1, val2, val3, val4, val5};
                order.push_back(skey);
            }
        }
        fclose(gf_fp);
        if (inputKey == "-ALL-") {
            // Execute synchronously in the same order as in qsh_location_test.txt
            for (const auto& key : order) {
                auto it = data.find(key);
                if (it != data.end()) {
                    executeTest(it->second);
                }
            }
        } else if (data.find(inputKey) != data.end()) {
            executeTest(data[inputKey]);
        } else {
            printf("test not defined\n");
        }
        if (isInitialized) {
            test_loc_start(QUIT_REQUEST, 0);
        }
    } else {
        LOC_LOGe("Cannot open qsh_location_test.txt for read!");
        printf("Cannot open qsh_location_test.txt for read!\n");
        return -1;
    }
    return ret;
}

static int locSessionStart() {

    int ret = -1;
    char* pch;
    uint locRate = 1000;
    char str[BUFFERSIZE];

    printf("Enter rate in milliseconds (>=1000): ");
    pch = fgets(str, BUFFERSIZE, stdin);
    if (pch != NULL) {
        locRate = atoi(pch);
    }

    //PDR mode selection
    char pdrMode_buf[8];
    printf("Enter PDR mode (c for casual, f for fitness): ");
    if (fgets(pdrMode_buf, sizeof(pdrMode_buf), stdin) != NULL) {
        if (pdrMode_buf[0] == 'c' || pdrMode_buf[0] == 'C') {
            g_pdr_mode = QSH_LOCATION_PDR_MODE_CASUAL;
            printf("PDR mode set to CASUAL\n");
        } else if (pdrMode_buf[0] == 'f' || pdrMode_buf[0] == 'F') {
            g_pdr_mode = QSH_LOCATION_PDR_MODE_FITNESS;
            printf("PDR mode set to FITNESS\n");
        } else {
            printf("Invalid selection, PDR mode unchanged\n");
        }
    }

    //Session mode selection
    char sessionMode_buf[8];
    printf("Enter session mode (n for normal, s for swim, "
           "t for stamina (deprecated), e for endurance): ");
    if (fgets(sessionMode_buf, sizeof(sessionMode_buf), stdin) != NULL) {
        if (sessionMode_buf[0] == 'n' || sessionMode_buf[0] == 'N') {
            g_session_mode = QSH_LOCATION_SESSION_MODE_NORMAL;
            printf("Session mode set to NORMAL\n");
        } else if (sessionMode_buf[0] == 's' || sessionMode_buf[0] == 'S') {
            g_session_mode = QSH_LOCATION_SESSION_MODE_SWIM;
            printf("Session mode set to SWIM\n");
        } else if (sessionMode_buf[0] == 't' || sessionMode_buf[0] == 'T') {
            g_session_mode = QSH_LOCATION_SESSION_MODE_STAMINA;
            printf("Session mode set to STAMINA (deprecated; prefer ENDURANCE)\n");
        } else if (sessionMode_buf[0] == 'e' || sessionMode_buf[0] == 'E') {
            g_session_mode = QSH_LOCATION_SESSION_MODE_ENDURANCE;
            printf("Session mode set to ENDURANCE\n");
        } else {
            printf("Invalid selection, session mode unchanged\n");
        }
    }

    ret = test_loc_start(LOCATION_START_REQUEST, locRate);
    locInProgress = 1;
    if (0 == ret) {
        printf("success\n");
    } else {
        printf("failed\n");
    }
    return ret;
}

static int locSessionStop() {
    int ret = test_loc_start(LOCATION_STOP_REQUEST, 0);
    locInProgress = 0;
    if (0 == ret) {
        printf("success\n");
    } else {
        printf("failed\n");
    }
    return ret;
}

static int dataSessionStart() {

    int ret = -1;
    char* pch;
    uint measRate = 1000;
    char str[BUFFERSIZE];

    printf("Enter rate in milliseconds (>=1000): ");
    pch = fgets(str, BUFFERSIZE, stdin);
    if (pch != NULL) {
        measRate = atoi(pch);
    }

    // Max Measurement Count
    printf("Enter maxMeasCount (0 = not_specified): ");
    pch = fgets(str, BUFFERSIZE, stdin);
    if (pch != NULL) {
        g_max_meas_count = atoi(pch);
    }

    ret = test_loc_start(DATA_START_REQUEST, measRate);
    measInProgress = 1;
    if (0 == ret) {
        printf("success\n");
    } else {
        printf("failed\n");
    }

    return ret;
}

static int dataSessionStop() {
    int ret = test_loc_start(DATA_STOP_REQUEST, 0);
    measInProgress = 0;
    if (0 == ret) {
        printf("success\n");
    } else {
        printf("failed\n");
    }
    return ret;
}

/*
 * TC2: Repeated Open/Close cycling.
 * Verifies M55 instance alloc/dealloc stability by running N×(OPEN→CLOSE)
 * without ever issuing an UPDATE. Expects 2 ACKs per iteration (OPEN + CLOSE).
 */
static bool executeTC2(int iterations, int timeoutSec) {
    if (locServiceStatus != SERVICE_AVAILABLE) {
        printf("qsh location sensor is unavailable!\n");
        return false;
    }

    const uint32_t expectedAcksPerIter = 2;
    uint32_t startAckCount = sAckCount;
    bool pass = true;

    LOC_LOGd("TC2 start: iterations=%d timeoutSec=%d", iterations, timeoutSec);

    printf("\n"
           "############################################################\n"
           "#################### EXECUTING_TC2 #########################\n"
           "## Repeated Open/Close cycling: %d iterations             ##\n"
           "############################################################\n",
           iterations);

    timeout.tv_sec = timeoutSec;
    timeout.tv_nsec = 0;

    for (int i = 0; i < iterations; i++) {
        printf("\n--- TC2 iteration %d/%d ---\n", i + 1, iterations);
        LOC_LOGd("TC2 iteration %d/%d", i + 1, iterations);
        isInitialized = false;

        int ret = test_loc_start(OPEN_REQUEST, 0);
        if (0 != ret) {
            printf("TC2 FAIL: OPEN failed at iteration %d\n", i + 1);
            LOC_LOGe("TC2 FAIL: OPEN failed at iteration %d", i + 1);
            pass = false;
            break;
        }

        ret = test_loc_start(QUIT_REQUEST, 0);
        if (-1 == ret) {
            printf("TC2 FAIL: CLOSE did not ACK at iteration %d\n", i + 1);
            LOC_LOGe("TC2 FAIL: CLOSE did not ACK at iteration %d", i + 1);
            pass = false;
            isInitialized = false;
            break;
        }
        isInitialized = false;
    }

    timeout.tv_sec = 10;
    timeout.tv_nsec = 0;

    uint32_t ackDelta = sAckCount - startAckCount;
    uint32_t expectedTotal = (uint32_t)iterations * expectedAcksPerIter;

    LOC_LOGd("TC2 done: ackDelta=%u expectedTotal=%u pass=%d", ackDelta, expectedTotal, pass);

    printf("\n"
           "#################### TC2_ACK_SUMMARY ####################\n"
           "TC2 ACK summary: received %u/%u ACKs\n"
           "TC2 RESULT: %s\n"
           "#########################################################\n",
           ackDelta, expectedTotal,
           (pass && ackDelta >= expectedTotal) ? "PASS" : "FAIL");

    return pass && (ackDelta >= expectedTotal);
}

/*
 * TC3: Start/Stop cycling within a single session.
 * Opens once, then cycles N×(start POSITION → stop → start MEAS → stop), then closes.
 * Expects 1 (OPEN) + 4*N (UPDATE ACKs) + 1 (CLOSE) ACKs total.
 */
static bool executeTC3(int iterations, int timeoutSec, uint32_t rate) {
    if (locServiceStatus != SERVICE_AVAILABLE) {
        printf("qsh location sensor is unavailable!\n");
        return false;
    }

    const uint32_t expectedAcksPerIter = 4;
    const uint32_t expectedTotal = 1 + (uint32_t)iterations * expectedAcksPerIter + 1;
    uint32_t startAckCount = sAckCount;
    bool pass = true;

    LOC_LOGd("TC3 start: iterations=%d timeoutSec=%d rate=%u", iterations, timeoutSec, rate);

    printf("\n"
           "############################################################\n"
           "#################### EXECUTING_TC3 #########################\n"
           "## Start/Stop cycling: %d iterations, rate=%ums           ##\n"
           "############################################################\n",
           iterations, rate);

    timeout.tv_sec = timeoutSec;
    timeout.tv_nsec = 0;

    isInitialized = false;
    int ret = test_loc_start(OPEN_REQUEST, 0);
    if (0 != ret) {
        printf("TC3 FAIL: OPEN failed\n");
        LOC_LOGe("TC3 FAIL: OPEN failed");
        pass = false;
        goto tc3_done;
    }

    for (int i = 0; i < iterations && pass; i++) {
        printf("\n--- TC3 iteration %d/%d ---\n", i + 1, iterations);
        LOC_LOGd("TC3 iteration %d/%d", i + 1, iterations);

        ret = test_loc_start(LOCATION_START_REQUEST, rate);
        if (0 != ret) {
            printf("TC3 FAIL: LOCATION_START failed at iteration %d\n", i + 1);
            LOC_LOGe("TC3 FAIL: LOCATION_START failed at iteration %d", i + 1);
            pass = false;
            break;
        }

        ret = test_loc_start(LOCATION_STOP_REQUEST, rate);
        if (0 != ret) {
            printf("TC3 FAIL: LOCATION_STOP failed at iteration %d\n", i + 1);
            LOC_LOGe("TC3 FAIL: LOCATION_STOP failed at iteration %d", i + 1);
            pass = false;
            break;
        }

        ret = test_loc_start(DATA_START_REQUEST, rate);
        if (0 != ret) {
            printf("TC3 FAIL: DATA_START failed at iteration %d\n", i + 1);
            LOC_LOGe("TC3 FAIL: DATA_START failed at iteration %d", i + 1);
            pass = false;
            break;
        }

        ret = test_loc_start(DATA_STOP_REQUEST, rate);
        if (0 != ret) {
            printf("TC3 FAIL: DATA_STOP failed at iteration %d\n", i + 1);
            LOC_LOGe("TC3 FAIL: DATA_STOP failed at iteration %d", i + 1);
            pass = false;
            break;
        }
    }

    test_loc_start(QUIT_REQUEST, 0);
    isInitialized = false;

tc3_done:
    timeout.tv_sec = 10;
    timeout.tv_nsec = 0;

    uint32_t ackDelta = sAckCount - startAckCount;
    LOC_LOGd("TC3 done: ackDelta=%u expectedTotal=%u pass=%d", ackDelta, expectedTotal, pass);
    printf("\n"
           "#################### TC3_ACK_SUMMARY ####################\n"
           "TC3 ACK summary: received %u/%u ACKs\n"
           "TC3 RESULT: %s\n"
           "#########################################################\n",
           ackDelta, expectedTotal,
           (pass && ackDelta >= expectedTotal) ? "PASS" : "FAIL");

    return pass && (ackDelta >= expectedTotal);
}

/*
 * TC4: Wait for first position fix (E2E data path validation).
 * Opens, starts a POSITION session, then blocks up to timeoutSec waiting for
 * at least one QSH_LOCATION_POSITION_EVENT to arrive. PASS = event received.
 */
static bool executeTC4(int timeoutSec, uint32_t rate) {
    if (locServiceStatus != SERVICE_AVAILABLE) {
        printf("qsh location sensor is unavailable!\n");
        return false;
    }

    bool pass = false;

    LOC_LOGd("TC4 start: timeoutSec=%d rate=%u", timeoutSec, rate);

    printf("\n"
           "## Wait-for-first-fix: timeout=%ds, rate=%ums             ##\n"
           "############################################################\n",
           timeoutSec, rate);

    g_position_event_received = 0;
    isInitialized = false;

    if (0 != test_loc_start(OPEN_REQUEST, 0)) {
        printf("TC4 FAIL: OPEN failed\n");
        LOC_LOGe("TC4 FAIL: OPEN failed");
        goto tc4_done;
    }

    if (0 != test_loc_start(LOCATION_START_REQUEST, rate)) {
        printf("TC4 FAIL: LOCATION_START failed\n");
        LOC_LOGe("TC4 FAIL: LOCATION_START failed");
        test_loc_start(QUIT_REQUEST, 0);
        goto tc4_done;
    }

    printf("TC4: waiting up to %d seconds for first position event...\n", timeoutSec);
    {
        int elapsed = 0;
        while (elapsed < timeoutSec && !g_position_event_received) {
            sleep(1);
            elapsed++;
            if (elapsed % 10 == 0) {
                printf("TC4: still waiting... %d/%d s\n", elapsed, timeoutSec);
            }
        }
    }

    pass = (g_position_event_received != 0);
    printf("TC4: position event %s\n", pass ? "RECEIVED" : "NOT received (timeout)");
    LOC_LOGd("TC4: position event %s after %ds", pass ? "RECEIVED" : "NOT received", timeoutSec);

    test_loc_start(LOCATION_STOP_REQUEST, rate);
    test_loc_start(QUIT_REQUEST, 0);
    isInitialized = false;

tc4_done:
    timeout.tv_sec = 10;
    timeout.tv_nsec = 0;
    g_position_event_received = 0;

    printf("\n"
           "#################### TC4_RESULT #########################\n"
           "TC4 RESULT: %s\n"
           "#########################################################\n",
           pass ? "PASS" : "FAIL");

    return pass;
}

/*
 * TC5: Wait for first complete measurement epoch (E2E raw-meas data path).
 * Opens, starts a MEAS_AND_CLK session, then blocks up to timeoutSec waiting
 * for a fully-reassembled epoch. PASS = epoch assembled within timeout.
 */
static bool executeTC5(int timeoutSec, uint32_t rate) {
    if (locServiceStatus != SERVICE_AVAILABLE) {
        printf("qsh location sensor is unavailable!\n");
        return false;
    }

    bool pass = false;

    LOC_LOGd("TC5 start: timeoutSec=%d rate=%u", timeoutSec, rate);

    printf("\n"
           "############################################################\n"
           "#################### EXECUTING_TC5 #########################\n"
           "## Wait-for-meas-epoch: timeout=%ds, rate=%ums            ##\n"
           "############################################################\n",
           timeoutSec, rate);

    g_meas_epoch_received = 0;
    isInitialized = false;

    if (0 != test_loc_start(OPEN_REQUEST, 0)) {
        printf("TC5 FAIL: OPEN failed\n");
        LOC_LOGe("TC5 FAIL: OPEN failed");
        goto tc5_done;
    }

    if (0 != test_loc_start(DATA_START_REQUEST, rate)) {
        printf("TC5 FAIL: DATA_START failed\n");
        LOC_LOGe("TC5 FAIL: DATA_START failed");
        test_loc_start(QUIT_REQUEST, 0);
        goto tc5_done;
    }

    printf("TC5: waiting up to %d seconds for first complete measurement epoch...\n", timeoutSec);
    {
        int elapsed = 0;
        while (elapsed < timeoutSec && !g_meas_epoch_received) {
            sleep(1);
            elapsed++;
            if (elapsed % 10 == 0) {
                printf("TC5: still waiting... %d/%d s\n", elapsed, timeoutSec);
            }
        }
    }

    pass = (g_meas_epoch_received != 0);
    printf("TC5: measurement epoch %s\n", pass ? "RECEIVED" : "NOT received (timeout)");
    LOC_LOGd("TC5: meas epoch %s after %ds", pass ? "RECEIVED" : "NOT received", timeoutSec);

    test_loc_start(DATA_STOP_REQUEST, rate);
    test_loc_start(QUIT_REQUEST, 0);
    isInitialized = false;

tc5_done:
    timeout.tv_sec = 10;
    timeout.tv_nsec = 0;
    g_meas_epoch_received = 0;

    printf("\n"
           "#################### TC5_RESULT #########################\n"
           "TC5 RESULT: %s\n"
           "#########################################################\n",
           pass ? "PASS" : "FAIL");

    return pass;
}

/*
 * TC6: OPEN ACK capabilities and version validation.
 * Sends OPEN, captures ACK payload, validates:
 *   command == QSH_LOCATION_MSGID_QSH_LOCATION_OPEN (512),
 *   version != 0, capabilities has both CAP_POSITION (0x01) and CAP_MEAS_CLK (0x02) set.
 * Note: the error field in the ACK reflects the driver's internal status encoding
 * and is not used as a pass/fail criterion here.
 */
static bool executeTC6(int timeoutSec) {
    if (locServiceStatus != SERVICE_AVAILABLE) {
        printf("qsh location sensor is unavailable!\n");
        return false;
    }

    bool pass = false;

    LOC_LOGd("TC6 start: timeoutSec=%d", timeoutSec);

    printf("\n"
           "############################################################\n"
           "#################### EXECUTING_TC6 #########################\n"
           "## Capabilities + Version check on OPEN ACK               ##\n"
           "############################################################\n");

    timeout.tv_sec = timeoutSec;
    timeout.tv_nsec = 0;

    isInitialized = false;
    g_last_ack_error        = 0xFFFFFFFF;
    g_last_ack_version      = 0;
    g_last_ack_capabilities = 0;

    if (0 != test_loc_start(OPEN_REQUEST, 0)) {
        printf("TC6 FAIL: OPEN request did not complete\n");
        LOC_LOGe("TC6 FAIL: OPEN request did not complete");
        goto tc6_done;
    }

    printf("\n"
           "================ TC6_ACK_FIELDS ================\n"
           "  error        = %u\n"
           "  command      = %u  (expect 512 = OPEN msg_id)\n"
           "  version      = 0x%08X  (expect non-zero)\n"
           "  capabilities = 0x%08X\n"
           "    CAP_POSITION (0x01) : %s\n"
           "    CAP_MEAS_CLK (0x02) : %s\n"
           "================================================\n",
           g_last_ack_error,
           g_last_ack_command,
           g_last_ack_version,
           g_last_ack_capabilities,
           (g_last_ack_capabilities & 0x01) ? "SUPPORTED" : "not reported",
           (g_last_ack_capabilities & 0x02) ? "SUPPORTED" : "not reported");

    pass = (g_last_ack_command  == QSH_LOCATION_MSGID_QSH_LOCATION_OPEN) &&
           (g_last_ack_version  != 0) &&
           ((g_last_ack_capabilities & 0x03) == 0x03);

    LOC_LOGd("TC6 ACK fields: error=%u cmd=%u version=0x%X caps=0x%X pass=%d",
             g_last_ack_error, g_last_ack_command,
             g_last_ack_version, g_last_ack_capabilities, pass);

    test_loc_start(QUIT_REQUEST, 0);
    isInitialized = false;

tc6_done:
    timeout.tv_sec = 10;
    timeout.tv_nsec = 0;

    printf("\n"
           "#################### TC6_RESULT #########################\n"
           "TC6 RESULT: %s\n"
           "#########################################################\n",
           pass ? "PASS" : "FAIL");

    return pass;
}

/*
 * TC7: Request type switch within a single session.
 * Opens once, starts POSITION → stops → starts MEAS_AND_CLK → stops → closes.
 * Verifies the UPDATE message type transition is handled correctly.
 * Expects 1 (OPEN) + 4 (UPDATE ACKs) + 1 (CLOSE) = 6 ACKs.
 */
static bool executeTC7(int timeoutSec, uint32_t rate) {
    if (locServiceStatus != SERVICE_AVAILABLE) {
        printf("qsh location sensor is unavailable!\n");
        return false;
    }

    const uint32_t expectedAcks = 6;
    uint32_t startAckCount = sAckCount;
    bool pass = true;

    LOC_LOGd("TC7 start: timeoutSec=%d rate=%u", timeoutSec, rate);

    printf("\n"
           "############################################################\n"
           "#################### EXECUTING_TC7 #########################\n"
           "## Request type switch (POSITION→MEAS) rate=%ums          ##\n"
           "############################################################\n",
           rate);

    timeout.tv_sec = timeoutSec;
    timeout.tv_nsec = 0;

    isInitialized = false;

    if (0 != test_loc_start(OPEN_REQUEST, 0)) {
        printf("TC7 FAIL: OPEN failed\n");
        LOC_LOGe("TC7 FAIL: OPEN failed");
        pass = false;
        goto tc7_done;
    }

    if (0 != test_loc_start(LOCATION_START_REQUEST, rate)) {
        printf("TC7 FAIL: LOCATION_START failed\n");
        LOC_LOGe("TC7 FAIL: LOCATION_START failed");
        pass = false;
        goto tc7_cleanup;
    }
    printf("TC7: POSITION session active\n");
    LOC_LOGd("TC7: POSITION session active");

    if (0 != test_loc_start(LOCATION_STOP_REQUEST, rate)) {
        printf("TC7 FAIL: LOCATION_STOP failed\n");
        LOC_LOGe("TC7 FAIL: LOCATION_STOP failed");
        pass = false;
        goto tc7_cleanup;
    }
    printf("TC7: POSITION session stopped; switching to MEAS_AND_CLK\n");
    LOC_LOGd("TC7: POSITION stopped; switching to MEAS_AND_CLK");

    if (0 != test_loc_start(DATA_START_REQUEST, rate)) {
        printf("TC7 FAIL: DATA_START failed\n");
        LOC_LOGe("TC7 FAIL: DATA_START failed");
        pass = false;
        goto tc7_cleanup;
    }
    printf("TC7: MEAS_AND_CLK session active\n");
    LOC_LOGd("TC7: MEAS_AND_CLK session active");

    if (0 != test_loc_start(DATA_STOP_REQUEST, rate)) {
        printf("TC7 FAIL: DATA_STOP failed\n");
        LOC_LOGe("TC7 FAIL: DATA_STOP failed");
        pass = false;
    }

tc7_cleanup:
    test_loc_start(QUIT_REQUEST, 0);
    isInitialized = false;

tc7_done:
    timeout.tv_sec = 10;
    timeout.tv_nsec = 0;

    {
        uint32_t ackDelta = sAckCount - startAckCount;
        LOC_LOGd("TC7 done: ackDelta=%u expectedAcks=%u pass=%d", ackDelta, expectedAcks, pass);
        printf("\n"
               "#################### TC7_ACK_SUMMARY ####################\n"
               "TC7 ACK summary: received %u/%u ACKs\n"
               "TC7 RESULT: %s\n"
               "#########################################################\n",
               ackDelta, expectedAcks,
               (pass && ackDelta >= expectedAcks) ? "PASS" : "FAIL");

        return pass && (ackDelta >= expectedAcks);
    }
}

/*
 * TCALL: Universal test suite — runs TC1, TC2, TC3, TC6, TC7, and optionally
 * TC4 and TC5 (E2E) in sequence, then prints a consolidated PASS/FAIL report.
 * Order: TC6 (pre-flight) → TC2 → TC3 → TC7 → TC1 → TC4 → TC5 (if !skipE2E)
 * Parameters shared across all TCs:
 *   timeoutSec  — ACK timeout for TC2/TC3/TC6/TC7 and data-event timeout for TC4/TC5
 *   rate        — reporting interval for TC3/TC4/TC5/TC7
 *   iterations  — cycle count for TC2 and TC3
 *   skipE2E     — if true, TC4 and TC5 are skipped (bench testing without RF)
 */
static bool executeAllTC(int timeoutSec, uint32_t rate, int iterations, bool skipE2E) {
    if (locServiceStatus != SERVICE_AVAILABLE) {
        printf("qsh location sensor is unavailable!\n");
        return false;
    }

    typedef struct {
        const char* name;
        bool        pass;
        bool        skipped;
    } TCResult;

    TCResult results[7];
    int      nResults = 0;
    bool     allPass  = true;

    LOC_LOGd("TCALL start: timeoutSec=%d rate=%u iterations=%d skipE2E=%d",
             timeoutSec, rate, iterations, skipE2E);

    printf("\n"
           "############################################################\n"
           "#################### EXECUTING_TCALL #######################\n"
           "## Universal Test Suite                                    ##\n"
           "## timeout=%ds  rate=%ums  iterations=%d  skipE2E=%s     ##\n"
           "############################################################\n",
           timeoutSec, rate, iterations, skipE2E ? "YES" : "NO");

    print_timestamp("TCALL start");

    /* TC6 first — pre-flight check */
    printf("\n[TCALL 1/7] Running TC6 (capabilities + version check)...\n");
    {
        bool pass = executeTC6(timeoutSec);
        results[nResults++] = {"TC6 (capabilities + version)", pass, false};
        if (!pass) allPass = false;
    }

    /* TC2 — OPEN/CLOSE cycling */
    printf("\n[TCALL 2/7] Running TC2 (repeated OPEN/CLOSE cycling)...\n");
    {
        bool pass = executeTC2(iterations, timeoutSec);
        results[nResults++] = {"TC2 (OPEN/CLOSE cycling)", pass, false};
        if (!pass) allPass = false;
    }

    /* TC3 — start/stop cycling within session */
    printf("\n[TCALL 3/7] Running TC3 (start/stop cycling within session)...\n");
    {
        bool pass = executeTC3(iterations, timeoutSec, rate);
        results[nResults++] = {"TC3 (start/stop cycling)", pass, false};
        if (!pass) allPass = false;
    }

    /* TC7 — request type switch */
    printf("\n[TCALL 4/7] Running TC7 (request type switch POSITION->MEAS)...\n");
    {
        bool pass = executeTC7(timeoutSec, rate);
        results[nResults++] = {"TC7 (request type switch)", pass, false};
        if (!pass) allPass = false;
    }

    /* TC1 — two concurrent clients */
    printf("\n[TCALL 5/7] Running TC1 (two concurrent clients)...\n");
    {
        bool pass = executeTC1();
        results[nResults++] = {"TC1 (two concurrent clients)", pass, false};
        if (!pass) allPass = false;
    }

    /* TC4 — E2E position fix */
    if (skipE2E) {
        printf("\n[TCALL 6/7] TC4 (first position fix) SKIPPED (--skipe2e)\n");
        results[nResults++] = {"TC4 (first position fix)", false, true};
    } else {
        printf("\n[TCALL 6/7] Running TC4 (wait for first position fix)...\n");
        bool pass = executeTC4(timeoutSec, rate);
        results[nResults++] = {"TC4 (first position fix)", pass, false};
        if (!pass) allPass = false;
    }

    /* TC5 — E2E measurement epoch */
    if (skipE2E) {
        printf("\n[TCALL 7/7] TC5 (first meas epoch) SKIPPED (--skipe2e)\n");
        results[nResults++] = {"TC5 (first meas epoch)", false, true};
    } else {
        printf("\n[TCALL 7/7] Running TC5 (wait for first measurement epoch)...\n");
        bool pass = executeTC5(timeoutSec, rate);
        results[nResults++] = {"TC5 (first meas epoch)", pass, false};
        if (!pass) allPass = false;
    }

    print_timestamp("TCALL end");

    /* Consolidated report */
    printf("\n"
           "############################################################\n"
           "#################### TCALL_REPORT ##########################\n"
           "############################################################\n");
    printf("  %-34s  %s\n", "Test Case", "Result");
    printf("  %-34s  %s\n", "----------------------------------", "-------");
    for (int i = 0; i < nResults; i++) {
        const char* verdict = results[i].skipped ? "SKIPPED" :
                              results[i].pass    ? "PASS"    : "FAIL";
        printf("  %-34s  %s\n", results[i].name, verdict);
        LOC_LOGd("TCALL result [%d]: %s = %s", i + 1, results[i].name, verdict);
    }
    printf("############################################################\n"
           "TCALL OVERALL RESULT: %s\n"
           "############################################################\n",
           allPass ? "PASS" : "FAIL");

    LOC_LOGd("TCALL done: overall=%s", allPass ? "PASS" : "FAIL");

    return allPass;
}

static bool executeTC1() {
    if (locServiceStatus != SERVICE_AVAILABLE) {
        printf("qsh location sensor is unavailable!\n");
        return false;
    }

    struct ClientState {
        const char* name;
        unique_ptr<ISession> session;
        bool initialized;
    };

    auto createClientSession = [](const char* clientName) -> unique_ptr<ISession> {
        unique_ptr<sessionFactory> factory = make_unique<sessionFactory>();
        if (nullptr == factory) {
            printf("%s: failed to create factory instance\n", clientName);
            return nullptr;
        }

        unique_ptr<ISession> session(factory->getSession());
        if (nullptr == session) {
            printf("%s: failed to create session\n", clientName);
            return nullptr;
        }

        int ret = session->open();
        if (-1 == ret) {
            printf("%s: failed to open session\n", clientName);
            return nullptr;
        }

        ISession::errorCallBack error_cb = [clientName](ISession::error error) {
            LOC_LOGe("%s error occurred: %d!", clientName, error);
            printf("%s ADSP SSR occured ", clientName);
            if (error == com::quic::sensinghub::session::V1_0::ISession::RESET) {
                printf("\nPress ENTER to show the menu\n");
            }
        };

        ret = session->setCallBacks(mySuid, nullptr, error_cb, event_cb);
        if (0 != ret) {
            printf("%s: set callbacks failed\n", clientName);
            session->close();
            return nullptr;
        }

        lookup.getAttributes(session, mySuid);
        return session;
    };

    auto sendRequestNoWait = [&createClientSession](ClientState& client, uint32_t request,
                                                    uint32_t rate,
                                                    qsh_location_pdr_mode pdrMode,
                                                    qsh_location_session_mode sessionMode,
                                                    uint32_t maxMeasCount) -> int {
        unique_ptr<ISession> savedSession = std::move(myIsession);
        bool savedInitialized = isInitialized;
        qsh_location_pdr_mode savedPdrMode = g_pdr_mode;
        qsh_location_session_mode savedSessionMode = g_session_mode;
        uint32_t savedMaxMeasCount = g_max_meas_count;
        int ret = 0;

        myIsession = std::move(client.session);
        isInitialized = client.initialized;
        g_pdr_mode = pdrMode;
        g_session_mode = sessionMode;
        g_max_meas_count = maxMeasCount;

        if (!myIsession) {
            myIsession = createClientSession(client.name);
            if (!myIsession) {
                ret = -1;
                goto restore;
            }
        }

        if (!isInitialized) {
            printf("\n"
                   "================ TC1_SEND_REQUEST ================\n"
                   "CLIENT=%s REQUEST=OPEN\n"
                   "==================================================\n",
                   client.name);
            send_open_req();
            isInitialized = true;
            printf("%s: sent open request\n", client.name);
        }

        switch (request) {
        case OPEN_REQUEST:
            break;
        case LOCATION_START_REQUEST:
            printf("\n"
            "================ TC1_SEND_REQUEST ================\n"
            "CLIENT=%s REQUEST=START_POSITION RATE_MS=%u PDR_MODE=%d SESSION_MODE=%d MAX_MEAS=%u\n"
            "==================================================\n",
            client.name, rate, pdrMode, sessionMode, maxMeasCount);
            send_update_req(true, QSH_LOCATION_POSITION_REQUEST, rate);
            printf("%s: sent start position request\n", client.name);
            break;
        case LOCATION_STOP_REQUEST:
            printf("\n"
            "================ TC1_SEND_REQUEST ================\n"
            "CLIENT=%s REQUEST=STOP_POSITION RATE_MS=%u PDR_MODE=%d SESSION_MODE=%d MAX_MEAS=%u\n"
            "==================================================\n",
            client.name, rate, pdrMode, sessionMode, maxMeasCount);
            send_update_req(false, QSH_LOCATION_POSITION_REQUEST, rate);
            printf("%s: sent stop position request\n", client.name);
            break;
        case DATA_START_REQUEST:
            printf("\n"
            "================ TC1_SEND_REQUEST ================\n"
            "CLIENT=%s REQUEST=START_MEAS RATE_MS=%u PDR_MODE=%d SESSION_MODE=%d MAX_MEAS=%u\n"
            "==================================================\n",
            client.name, rate, pdrMode, sessionMode, maxMeasCount);
            send_update_req(true, QSH_LOCATION_MEAS_AND_CLK_REQUEST, rate);
            printf("%s: sent start measurement request\n", client.name);
            break;
        case DATA_STOP_REQUEST:
            printf("\n"
            "================ TC1_SEND_REQUEST ================\n"
            "CLIENT=%s REQUEST=STOP_MEAS RATE_MS=%u PDR_MODE=%d SESSION_MODE=%d MAX_MEAS=%u\n"
            "==================================================\n",
            client.name, rate, pdrMode, sessionMode, maxMeasCount);
            send_update_req(false, QSH_LOCATION_MEAS_AND_CLK_REQUEST, rate);
            printf("%s: sent stop measurement request\n", client.name);
            break;
        case QUIT_REQUEST:
            printf("\n"
            "================ TC1_SEND_REQUEST ================\n"
            "CLIENT=%s REQUEST=CLOSE\n"
            "==================================================\n",
            client.name);
            send_close_req();
            printf("%s: sent close request\n", client.name);
            isInitialized = false;
            break;
        default:
            ret = -1;
            break;
        }

restore:
        client.session = std::move(myIsession);
        client.initialized = isInitialized;
        myIsession = std::move(savedSession);
        isInitialized = savedInitialized;
        g_pdr_mode = savedPdrMode;
        g_session_mode = savedSessionMode;
        g_max_meas_count = savedMaxMeasCount;
        return ret;
    };

    ClientState client1 = {"client1", nullptr, false};
    ClientState client2 = {"client2", nullptr, false};
    const uint32_t expectedAckCount = 12;
    uint32_t startAckCount = sAckCount;
    uint32_t ackDelta = 0;

    LOC_LOGd("TC1 start: expectedAcks=%u", expectedAckCount);

    printf("\n"
           "############################################################\n"
           "#################### EXECUTING_TC1 #########################\n"
           "############################################################\n");

    if (0 != sendRequestNoWait(client1, OPEN_REQUEST, 0,
                               QSH_LOCATION_PDR_MODE_FITNESS,
                               QSH_LOCATION_SESSION_MODE_NORMAL, 5)) {
        goto cleanup;
    }
    if (0 != sendRequestNoWait(client1, LOCATION_START_REQUEST, 1000,
                               QSH_LOCATION_PDR_MODE_FITNESS,
                               QSH_LOCATION_SESSION_MODE_NORMAL, 5)) {
        goto cleanup;
    }
    if (0 != sendRequestNoWait(client2, OPEN_REQUEST, 0,
                               QSH_LOCATION_PDR_MODE_CASUAL,
                               QSH_LOCATION_SESSION_MODE_STAMINA, 0)) {
        goto cleanup;
    }
    if (0 != sendRequestNoWait(client1, DATA_START_REQUEST, 1000,
                               QSH_LOCATION_PDR_MODE_FITNESS,
                               QSH_LOCATION_SESSION_MODE_NORMAL, 5)) {
        goto cleanup;
    }
    if (0 != sendRequestNoWait(client2, LOCATION_START_REQUEST, 1000,
                               QSH_LOCATION_PDR_MODE_CASUAL,
                               QSH_LOCATION_SESSION_MODE_STAMINA, 0)) {
        goto cleanup;
    }
    if (0 != sendRequestNoWait(client2, DATA_START_REQUEST, 1000,
                               QSH_LOCATION_PDR_MODE_CASUAL,
                               QSH_LOCATION_SESSION_MODE_STAMINA, 6)) {
        goto cleanup;
    }

    sleep(3);

    sendRequestNoWait(client1, LOCATION_STOP_REQUEST, 1000,
                      QSH_LOCATION_PDR_MODE_FITNESS,
                      QSH_LOCATION_SESSION_MODE_NORMAL, 5);
    sendRequestNoWait(client1, DATA_STOP_REQUEST, 1000,
                      QSH_LOCATION_PDR_MODE_FITNESS,
                      QSH_LOCATION_SESSION_MODE_NORMAL, 5);
    sendRequestNoWait(client2, LOCATION_STOP_REQUEST, 1000,
                      QSH_LOCATION_PDR_MODE_CASUAL,
                      QSH_LOCATION_SESSION_MODE_STAMINA, 0);
    sendRequestNoWait(client2, DATA_STOP_REQUEST, 1000,
                      QSH_LOCATION_PDR_MODE_CASUAL,
                      QSH_LOCATION_SESSION_MODE_STAMINA, 6);

cleanup:
    sendRequestNoWait(client1, QUIT_REQUEST, 0,
                      QSH_LOCATION_PDR_MODE_FITNESS,
                      QSH_LOCATION_SESSION_MODE_NORMAL, 5);
    sendRequestNoWait(client2, QUIT_REQUEST, 0,
                      QSH_LOCATION_PDR_MODE_CASUAL,
                      QSH_LOCATION_SESSION_MODE_STAMINA, 6);

    sleep(2);

    ackDelta = sAckCount - startAckCount;
    LOC_LOGd("TC1 done: ackDelta=%u expectedAckCount=%u", ackDelta, expectedAckCount);
    printf("\n"
           "#################### TC1_ACK_SUMMARY ####################\n"
           "TC1 ACK summary: received %u/%u ACKs\n"
           "TC1 RESULT: %s\n"
           "#########################################################\n",
           ackDelta, expectedAckCount,
           (ackDelta < expectedAckCount) ? "FAIL" : "PASS");

    if (ackDelta > expectedAckCount) {
        printf("\n"
               "#################### TC1_ACK_WARNING ####################\n"
               "TC1 WARNING: received %u extra ACK(s)\n"
               "#########################################################\n",
               ackDelta - expectedAckCount);
    }

    if (client1.session) {
        client1.session->close();
        client1.session.reset();
    }
    if (client2.session) {
        client2.session->close();
        client2.session.reset();
    }

    return (ackDelta >= expectedAckCount);
}

static void print_cli_usage() {
    printf("\nUsage: qsh_location_test_wear [OPTIONS]\n\n"
           "========================================================================\n"
           " MODES OF OPERATION\n"
           "========================================================================\n\n"

           "1) INTERACTIVE MENU MODE  (no arguments)\n"
           "   Launch with no arguments to enter the interactive terminal menu.\n"
           "   The app discovers the 'location' sensor via SUID lookup and presents\n"
           "   a menu that refreshes automatically when the sensor state changes.\n\n"
           "   Menu options:\n"
           "     0   Open driver (sends OPEN request, required before any session)\n"
           "     1   Toggle location session start/stop\n"
           "     2   Toggle measurement+clock session start/stop\n"
           "     3   Start location session  (prompts for rate, PDR mode, session mode)\n"
           "     4   Stop  location session\n"
           "     5   Start measurement+clock session  (prompts for rate, maxMeasCount)\n"
           "     6   Stop  measurement+clock session\n"
           "     7   Toggle verbose console output on/off\n"
           "   Test cases (enter full number, multi-digit input supported):\n"
           "     8   TC1  - two concurrent clients (expects 12 ACKs)\n"
           "     9   TC1  - 100 iterations, stops on first failure\n"
           "     10  TC2  - repeated OPEN/CLOSE cycling (default 5 iterations)\n"
           "     11  TC3  - start/stop cycling within session (default 5 iterations)\n"
           "     12  TC4  - wait for first position fix, E2E (default 60s timeout)\n"
           "     13  TC5  - wait for first meas epoch, E2E (default 60s timeout)\n"
           "     14  TC6  - capabilities + version check on OPEN ACK\n"
           "     15  TC7  - request type switch POSITION -> MEAS, single pass\n"
           "     16  TCALL- run all TCs in sequence + consolidated report\n"
           "     q   Quit cleanly (stops any active session, sends CLOSE)\n\n"
           "   Example:\n"
           "     qsh_location_test_wear\n\n"

           "------------------------------------------------------------------------\n\n"

           "2) FILE-BASED BATCH MODE  (<key>  or  -ALL-)\n"
           "   Pass a single argument that does NOT start with '--'.\n"
           "   The app reads /vendor/etc/qsh_location_test.txt and executes the\n"
           "   matching entry (or all entries when key is '-ALL-').\n\n"
           "   Config file format  (one entry per line):\n"
           "     <key> = <scenario>,<rate_ms>,<duration_sec>,<pdrMode>,<sessionMode>\n\n"
           "   Field values:\n"
           "     scenario   : 1  = start+stop location\n"
           "                  2  = start+stop measurement+clock\n"
           "                  10 = sleep for <duration_sec> seconds\n"
           "                  11 = start location only (no auto-stop)\n"
           "                  12 = stop  location only\n"
           "                  21 = start measurement only (no auto-stop)\n"
           "                  22 = stop  measurement only\n"
           "                  28 = TC1:  two concurrent clients\n"
           "                           (field2/field3/field4/field5 unused)\n"
           "                  29 = TC1x100: TC1 repeated 100 times, stop on failure\n"
           "                           (field2/field3/field4/field5 unused)\n"
           "                  30 = TC2:  repeated OPEN/CLOSE cycling\n"
           "                           field2=iterations, field3=timeout_sec\n"
           "                  31 = TC3:  start/stop cycling within session\n"
           "                           field2=iterations, field3=timeout_sec\n"
           "                           (rate fixed at 1000ms in file mode)\n"
           "                  32 = TC4:  wait for first position fix (E2E)\n"
           "                           field2=timeout_sec, field3=rate_ms\n"
           "                  33 = TC5:  wait for first meas epoch (E2E)\n"
           "                           field2=timeout_sec, field3=rate_ms\n"
           "                  34 = TC6:  capabilities + version check on OPEN ACK\n"
           "                           field2=timeout_sec\n"
           "                  35 = TC7:  request type switch POSITION->MEAS\n"
           "                           field2=timeout_sec, field3=rate_ms\n"
           "                  36 = TCALL: universal suite (all TCs in sequence)\n"
           "                           field2=timeout_sec, field3=rate_ms\n"
           "                           field4=iterations (for TC2/TC3)\n"
           "                           field5=skipE2E (0=run TC4+TC5, 1=skip)\n"
           "     rate_ms    : reporting interval in milliseconds\n"
           "                  (reused as field2/field3 per TC scenario — see above)\n"
           "     duration_sec: how long to collect data (used by scenarios 1, 2, 10)\n"
           "     pdrMode    : 1 = CASUAL,  2 = FITNESS\n"
           "     sessionMode: 1 = NORMAL,  2 = SWIM,  3 = STAMINA (deprecated),\n"
           "                  4 = ENDURANCE\n\n"
           "   Examples:\n"
           "     # Run a single named test\n"
           "     qsh_location_test_wear TC_LOC_BASIC\n\n"
           "     # Run all tests in file order\n"
           "     qsh_location_test_wear -ALL-\n\n"
           "   Sample /vendor/etc/qsh_location_test.txt:\n"
           "     TC_LOC_BASIC   = 1,1000,30,1,1\n"
           "     TC_MEAS_FIT    = 2,1000,60,2,1\n"
           "     TC_SLEEP       = 10,0,5,1,1\n"
           "     TC_LOC_SWIM    = 1,2000,30,1,2\n"
           "     TC1_CONCURRENT = 28,0,0,1,1\n"
           "     TC1_STRESS     = 29,0,0,1,1\n"
           "     TC2_STRESS     = 30,10,30,1,1\n"
           "     TC3_CYCLE      = 31,5,30,1,1\n"
           "     TC4_FIRST_FIX  = 32,90,1000,1,1\n"
           "     TC5_FIRST_MEAS = 33,90,1000,1,1\n"
           "     TC6_CAPS       = 34,30,0,1,1\n"
           "     TC7_SWITCH     = 35,30,1000,1,1\n"
           "     TCALL_FULL     = 36,60,1000,5,0\n"
           "     TCALL_BENCH    = 36,30,1000,5,1\n\n"

           "------------------------------------------------------------------------\n\n"

           "3) CLI SINGLE-SHOT MODE  (--<flag> [args])\n"
           "   Pass at least one argument starting with '--' for non-interactive use.\n"
           "   Useful for scripting, automation, and ADB shell one-liners.\n\n"
           "   Operations (pick one):\n"
           "     --open             Send OPEN request only            [menu: 0]\n"
           "     --startloc         Start a location (position) session [menu: 1/3]\n"
           "     --stoploc          Stop a location session            [menu: 1/4]\n"
           "     --startdata        Start a measurement+clock session  [menu: 2/5]\n"
           "     --stopdata         Stop a measurement session         [menu: 2/6]\n"
           "     --quit             Send CLOSE and exit\n"
           "     --tc1              TC1: two concurrent clients (expects 12 ACKs) [menu: 8]\n"
           "     --tc1x100          TC1 x100: stress-test, stops on first failure  [menu: 9]\n"
           "     --tc2              TC2: repeated OPEN/CLOSE cycling               [menu: 10]\n"
           "     --tc3              TC3: start/stop cycling within session          [menu: 11]\n"
           "     --tc4              TC4: wait for first position fix (E2E)          [menu: 12]\n"
           "     --tc5              TC5: wait for first meas epoch (E2E)            [menu: 13]\n"
           "     --tc6              TC6: capabilities + version check on OPEN ACK  [menu: 14]\n"
           "     --tc7              TC7: request type switch POSITION->MEAS         [menu: 15]\n"
           "     --tcall            TCALL: run all TCs in sequence + report         [menu: 16]\n\n"
           "   Parameters:\n"
           "     --rate <ms>          Reporting interval in ms (default: 1000)\n"
           "     --pdr <c|f>          PDR mode: c=CASUAL (default), f=FITNESS\n"
           "     --session <n|s|t|e>  n=NORMAL (default), s=SWIM,\n"
           "                          t=STAMINA (deprecated), e=ENDURANCE\n"
           "     --maxmeas <count>    Max SVs per epoch (default: 0 = not specified)\n"
           "     --duration <sec>     Collect for N seconds then auto-stop\n"
           "                          (omit to run until Ctrl+C or 'q'+Enter)\n"
           "     --timeout <sec>      Max seconds to wait for data event in TC4/TC5,\n"
           "                          or ACK timeout in TC2/TC3/TC6/TC7/TCALL (default: 60)\n"
           "     --iterations <n>     Iteration count for TC2/TC3/TCALL (default: 5)\n"
           "     --skipe2e            TCALL only: skip TC4 and TC5 (bench test, no RF needed)\n"
           "     --verbose            Enable verbose console output      [menu: 7 on]\n"
           "     --quiet              Disable verbose console output     [menu: 7 off]\n"
           "     --help / -h          Show this help text\n\n"
           "   Stopping a running session:\n"
           "     Press Ctrl+C  OR  type 'q' + Enter at any time to stop and exit cleanly.\n\n"
           "   Examples:\n"
           "     # Open driver only\n"
           "     qsh_location_test_wear --open\n\n"
           "     # Start location session (equivalent to menu 3)\n"
           "     qsh_location_test_wear --startloc --rate 1000 --pdr c --session n\n\n"
           "     # Stop location session (equivalent to menu 4)\n"
           "     qsh_location_test_wear --stoploc\n\n"
           "     # Start measurement+clock session (equivalent to menu 5)\n"
           "     qsh_location_test_wear --startdata --rate 1000 --maxmeas 10\n\n"
           "     # Stop measurement session (equivalent to menu 6)\n"
           "     qsh_location_test_wear --stopdata\n\n"
           "     # Verbose off (equivalent to menu 7 off)\n"
           "     qsh_location_test_wear --startloc --rate 1000 --quiet\n\n"
           "     # Verbose on (default; equivalent to menu 7 on)\n"
           "     qsh_location_test_wear --startloc --rate 1000 --verbose\n\n"
           "     # Auto-stop after 30 seconds\n"
           "     qsh_location_test_wear --startloc --rate 1000 --pdr c "
           "--session n --duration 30\n\n"
           "     # ENDURANCE position session\n"
           "     qsh_location_test_wear --startloc --rate 1000 --pdr c "
           "--session e --duration 30\n\n"
           "     # Measurement session for 60 seconds, cap at 10 SVs per epoch\n"
           "     qsh_location_test_wear --startdata --rate 1000 --maxmeas 10 --duration 60\n\n"
           "     # Fitness/swim session, runs until Ctrl+C or 'q'\n"
           "     qsh_location_test_wear --startloc --rate 2000 --pdr f --session s\n\n"
           "     # run TC1 once (equivalent to menu 8)\n"
           "     qsh_location_test_wear --tc1\n\n"
           "     # run TC1 up to 100 times, stop on first failure (equivalent to menu 9)\n"
           "     qsh_location_test_wear --tc1x100\n\n"
           "     # TC2: 10 open/close cycles, 30s ACK timeout\n"
           "     qsh_location_test_wear --tc2 --iterations 10 --timeout 30\n\n"
           "     # TC3: 5 start/stop cycles at 2000ms, 30s timeout per ACK\n"
           "     qsh_location_test_wear --tc3 --iterations 5 --rate 2000 --timeout 30\n\n"
           "     # TC4: wait up to 90s for first position fix at 1Hz\n"
           "     qsh_location_test_wear --tc4 --timeout 90 --rate 1000\n\n"
           "     # TC5: wait up to 90s for first complete measurement epoch\n"
           "     qsh_location_test_wear --tc5 --timeout 90 --rate 1000\n\n"
           "     # TC6: validate OPEN ACK capabilities and version\n"
           "     qsh_location_test_wear --tc6\n\n"
           "     # TC7: switch from POSITION to MEAS in one session\n"
           "     qsh_location_test_wear --tc7 --rate 1000\n\n"
           "     # TCALL: run all TCs with RF (full E2E suite)\n"
           "     qsh_location_test_wear --tcall --timeout 90 --rate 1000 --iterations 5\n\n"
           "     # TCALL: run all TCs without RF (bench, skip TC4 and TC5)\n"
           "     qsh_location_test_wear --tcall --timeout 30 --iterations 5 --skipe2e\n\n"

           "========================================================================\n\n");
}

int main(int argc, char *argv[]) {
    int ret = -1;
    int ret2 = -1;
    char buf[16], *p;
    int exit_loop = 0;
    uint locRate = 1000, measRate = 1000;
    char str[BUFFERSIZE];
    char* pch;

    pid = getpid();
    signum = SIGUSR2;
    timeout.tv_sec = 10;
    timeout.tv_nsec = 0;
    sigemptyset(&newmask);
    const loc_param_s_type gps_conf_params[] = {};
    UTIL_READ_CONF(LOC_PATH_GPS_CONF, gps_conf_params);

    LOC_LOGd("SIGRTMIN = %d, signum=%d", SIGRTMIN, signum);

    ret2 = sigaddset(&newmask, signum);

    LOC_LOGd("after sigaddset ret2=%d , errno=%d, signum=%d", ret2, errno, signum);
    pthread_sigmask(SIG_BLOCK, &newmask, NULL);
    sigfillset(&newmask);

    LOC_LOGd("Begin Location Test threadid = %ld", pthread_self());

    //retrieve suids for the specified sensor
    std::string sensorName = SENSOR_NAME;
    lookup.getSuid(sensorName);

    // Determine mode:
    //   CLI mode   : argc >= 2 and argv[1] starts with "--"
    //   File mode  : argc == 2 and argv[1] does NOT start with "--"
    //   Interactive: argc == 1
    bool cli_mode = (argc >= 2 && argv[1][0] == '-' && argv[1][1] == '-');

    if (cli_mode) {
        int  cli_op         = -1;
        uint32_t cli_rate   = 1000;
        int  cli_duration   = -1;   // -1 = run until Ctrl+C
        int  cli_timeout    = TC_DEFAULT_TIMEOUT_SEC;
        int  cli_iterations = TC_DEFAULT_ITERATIONS;
        bool cli_skipe2e    = false;

        for (int i = 1; i < argc; i++) {
            if (strcmp(argv[i], "--open") == 0) {
                cli_op = OPEN_REQUEST;
            } else if (strcmp(argv[i], "--startloc") == 0) {
                cli_op = LOCATION_START_REQUEST;
            } else if (strcmp(argv[i], "--stoploc") == 0) {
                cli_op = LOCATION_STOP_REQUEST;
            } else if (strcmp(argv[i], "--startdata") == 0) {
                cli_op = DATA_START_REQUEST;
            } else if (strcmp(argv[i], "--stopdata") == 0) {
                cli_op = DATA_STOP_REQUEST;
            } else if (strcmp(argv[i], "--quit") == 0) {
                cli_op = QUIT_REQUEST;
            } else if (strcmp(argv[i], "--tc1") == 0) {
                cli_op = TC1_REQUEST;
            } else if (strcmp(argv[i], "--tc1x100") == 0) {
                cli_op = TC1X100_REQUEST;
            } else if (strcmp(argv[i], "--tc2") == 0) {
                cli_op = TC2_REQUEST;
            } else if (strcmp(argv[i], "--tc3") == 0) {
                cli_op = TC3_REQUEST;
            } else if (strcmp(argv[i], "--tc4") == 0) {
                cli_op = TC4_REQUEST;
            } else if (strcmp(argv[i], "--tc5") == 0) {
                cli_op = TC5_REQUEST;
            } else if (strcmp(argv[i], "--tc6") == 0) {
                cli_op = TC6_REQUEST;
            } else if (strcmp(argv[i], "--tc7") == 0) {
                cli_op = TC7_REQUEST;
            } else if (strcmp(argv[i], "--tcall") == 0) {
                cli_op = TCALL_REQUEST;
            } else if (strcmp(argv[i], "--skipe2e") == 0) {
                cli_skipe2e = true;
            } else if (strcmp(argv[i], "--timeout") == 0 && i + 1 < argc) {
                cli_timeout = atoi(argv[++i]);
            } else if (strcmp(argv[i], "--iterations") == 0 && i + 1 < argc) {
                cli_iterations = atoi(argv[++i]);
            } else if (strcmp(argv[i], "--rate") == 0 && i + 1 < argc) {
                cli_rate = (uint32_t)atoi(argv[++i]);
            } else if (strcmp(argv[i], "--pdr") == 0 && i + 1 < argc) {
                char c = argv[++i][0];
                if (c == 'c' || c == 'C') {
                    g_pdr_mode = QSH_LOCATION_PDR_MODE_CASUAL;
                } else if (c == 'f' || c == 'F') {
                    g_pdr_mode = QSH_LOCATION_PDR_MODE_FITNESS;
                } else {
                    printf("CLI: unknown PDR mode '%c', using default (CASUAL)\n", c);
                }
            } else if (strcmp(argv[i], "--session") == 0 && i + 1 < argc) {
                char c = argv[++i][0];
                if (c == 'n' || c == 'N') {
                    g_session_mode = QSH_LOCATION_SESSION_MODE_NORMAL;
                } else if (c == 's' || c == 'S') {
                    g_session_mode = QSH_LOCATION_SESSION_MODE_SWIM;
                } else if (c == 't' || c == 'T') {
                    g_session_mode = QSH_LOCATION_SESSION_MODE_STAMINA;
                } else if (c == 'e' || c == 'E') {
                    g_session_mode = QSH_LOCATION_SESSION_MODE_ENDURANCE;
                } else {
                    printf("CLI: unknown session mode '%c', using default (NORMAL)\n", c);
                }
            } else if (strcmp(argv[i], "--maxmeas") == 0 && i + 1 < argc) {
                g_max_meas_count = (uint32_t)atoi(argv[++i]);
            } else if (strcmp(argv[i], "--duration") == 0 && i + 1 < argc) {
                cli_duration = atoi(argv[++i]);
            } else if (strcmp(argv[i], "--verbose") == 0) {
                bVerboseMode = true;
            } else if (strcmp(argv[i], "--quiet") == 0) {
                bVerboseMode = false;
            } else if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
                print_cli_usage();
                exit_loop = 1;
                goto cli_done;
            } else {
                printf("CLI: unknown argument '%s' (ignored)\n", argv[i]);
            }
        }

        if (cli_op == -1) {
            printf("CLI: no operation specified.\n");
            print_cli_usage();
            ret = -1;
            exit_loop = 1;
            goto cli_done;
        }

        LOC_LOGd("CLI mode: op=%d rate=%u duration=%d pdr=%d session=%d maxmeas=%u",
                 cli_op, cli_rate, cli_duration, g_pdr_mode, g_session_mode, g_max_meas_count);

        // TC1 and TC1x100 manage their own sessions; handle them before test_loc_start()
        if (cli_op == TC1_REQUEST) {
            bool pass = executeTC1();
            ret = pass ? 0 : -1;
            printf("CLI: TC1 %s\n", pass ? "PASS" : "FAIL");
            goto cli_done;
        } else if (cli_op == TC1X100_REQUEST) {
            bool tc1Pass = true;
            for (int i = 0; i < 100; ++i) {
                printf("\n"
                       "############################################################\n"
                       "################## TC1_REPEAT_%03d_OF_100 ##################\n"
                       "############################################################\n",
                       i + 1);
                tc1Pass = executeTC1();
                if (!tc1Pass) {
                    printf("\n"
                           "############################################################\n"
                           "########### TC1_REPEAT_STOPPED_AT_ITERATION_%02d ###########\n"
                           "############################################################\n",
                           i + 1);
                    break;
                }
            }
            ret = tc1Pass ? 0 : -1;
            printf("CLI: TC1x100 %s\n", tc1Pass ? "PASS" : "FAIL");
            goto cli_done;
        } else if (cli_op == TC2_REQUEST) {
            bool pass = executeTC2(cli_iterations, cli_timeout);
            ret = pass ? 0 : -1;
            printf("CLI: TC2 %s\n", pass ? "PASS" : "FAIL");
            goto cli_done;
        } else if (cli_op == TC3_REQUEST) {
            bool pass = executeTC3(cli_iterations, cli_timeout, cli_rate);
            ret = pass ? 0 : -1;
            printf("CLI: TC3 %s\n", pass ? "PASS" : "FAIL");
            goto cli_done;
        } else if (cli_op == TC4_REQUEST) {
            bool pass = executeTC4(cli_timeout, cli_rate);
            ret = pass ? 0 : -1;
            printf("CLI: TC4 %s\n", pass ? "PASS" : "FAIL");
            goto cli_done;
        } else if (cli_op == TC5_REQUEST) {
            bool pass = executeTC5(cli_timeout, cli_rate);
            ret = pass ? 0 : -1;
            printf("CLI: TC5 %s\n", pass ? "PASS" : "FAIL");
            goto cli_done;
        } else if (cli_op == TC6_REQUEST) {
            bool pass = executeTC6(cli_timeout);
            ret = pass ? 0 : -1;
            printf("CLI: TC6 %s\n", pass ? "PASS" : "FAIL");
            goto cli_done;
        } else if (cli_op == TC7_REQUEST) {
            bool pass = executeTC7(cli_timeout, cli_rate);
            ret = pass ? 0 : -1;
            printf("CLI: TC7 %s\n", pass ? "PASS" : "FAIL");
            goto cli_done;
        } else if (cli_op == TCALL_REQUEST) {
            bool pass = executeAllTC(cli_timeout, cli_rate,
                                     cli_iterations, cli_skipe2e);
            ret = pass ? 0 : -1;
            printf("CLI: TCALL %s\n", pass ? "PASS" : "FAIL");
            goto cli_done;
        }

        ret = test_loc_start(cli_op, cli_rate);

        if (0 == ret) {
            printf("CLI: operation succeeded\n");

            // For start operations, wait for data then stop
            if (cli_op == LOCATION_START_REQUEST || cli_op == DATA_START_REQUEST) {
                uint32_t stop_op = (cli_op == LOCATION_START_REQUEST) ?
                                   LOCATION_STOP_REQUEST : DATA_STOP_REQUEST;
                bool stopped_early = false;

                signal(SIGINT, sigint_handler);

                if (cli_duration >= 0) {
                    printf("CLI: collecting for %d second(s)..."
                           " Press Ctrl+C or 'q'+Enter to stop early.\n", cli_duration);
                    int elapsed = 0;
                    while (elapsed < cli_duration && !g_stop_flag) {
                        fd_set fds;
                        struct timeval tv;
                        tv.tv_sec = 1;
                        tv.tv_usec = 0;
                        FD_ZERO(&fds);
                        FD_SET(STDIN_FILENO, &fds);
                        if (select(STDIN_FILENO + 1, &fds, NULL, NULL, &tv) > 0) {
                            char ch = (char)getchar();
                            if (ch == 'q' || ch == 'Q') {
                                printf("\nCLI: 'q' received, stopping early...\n");
                                stopped_early = true;
                                break;
                            }
                        }
                        elapsed++;
                    }
                    if (g_stop_flag) {
                        printf("\nCLI: Ctrl+C received, stopping...\n");
                    }
                } else {
                    printf("CLI: collecting data... Press Ctrl+C or 'q'+Enter to stop.\n");
                    while (!g_stop_flag) {
                        fd_set fds;
                        struct timeval tv;
                        tv.tv_sec = 1;
                        tv.tv_usec = 0;
                        FD_ZERO(&fds);
                        FD_SET(STDIN_FILENO, &fds);
                        if (select(STDIN_FILENO + 1, &fds, NULL, NULL, &tv) > 0) {
                            char ch = (char)getchar();
                            if (ch == 'q' || ch == 'Q') {
                                printf("\nCLI: 'q' received, stopping...\n");
                                stopped_early = true;
                                break;
                            }
                        }
                    }
                    if (g_stop_flag) {
                        printf("\nCLI: Ctrl+C received, stopping...\n");
                    }
                }
                UNUSED_VAR(stopped_early);

                ret = test_loc_start(stop_op, 0);
                if (0 == ret) {
                    printf("CLI: stop succeeded\n");
                } else {
                    printf("CLI: stop failed\n");
                }
            }
        } else {
            printf("CLI: operation failed\n");
        }

        // Send CLOSE unless the operation was already QUIT or a TC variant
        // (they manage their own sessions)
        if (cli_op != QUIT_REQUEST &&
            cli_op != TC1_REQUEST && cli_op != TC1X100_REQUEST &&
            cli_op != TC2_REQUEST && cli_op != TC3_REQUEST &&
            cli_op != TC4_REQUEST && cli_op != TC5_REQUEST &&
            cli_op != TC6_REQUEST && cli_op != TC7_REQUEST &&
            cli_op != TCALL_REQUEST) {
            test_loc_start(QUIT_REQUEST, 0);
        }

cli_done:
        exit_loop = 1;
    } else if (argc == 2) {
        ret = loadReqFromFile(argv[1]);
        exit_loop = 1;
    }

    while (0 == exit_loop) {
        if (gMenuRefreshNeeded) {
            printMenu();
            fflush(stdout);
            gMenuRefreshNeeded = false;
        }

        ret2 = wait_for_input_or_timeout();
        if (ret2 < 0) {
            printf("Error: select failed !!\n");
            continue;
        }
        if (0 == ret2) {
            continue;
        }

        p = fgets(buf, 16, stdin);
        if (NULL == p) {
            printf("Error: fgets returned nullptr !!\n");
            continue;
        }

        if (p[0] == '\n') {
            gMenuRefreshNeeded = true;
            continue;
        }

        if (p[0] == 'q') {
            if (locInProgress) {
                ret = test_loc_start(LOCATION_STOP_REQUEST, locRate);
            }
            if (measInProgress) {
                ret = test_loc_start(DATA_STOP_REQUEST, measRate);
            }
            test_loc_start(QUIT_REQUEST, 0);
            exit_loop = 1;
        }

        if (locServiceStatus == SERVICE_AVAILABLE && isdigit(p[0])) {
            int cmd = atoi(p);
            if (cmd == 0) {
                test_loc_start(OPEN_REQUEST, 0);
            } else if (cmd == 1) {
                if (locInProgress) {
                    exit_loop = (locSessionStop() != 0);
                } else {
                    exit_loop = (locSessionStart() != 0);
                }
            } else if (cmd == 2) {
                if (measInProgress) {
                    exit_loop = (dataSessionStop() != 0);
                } else {
                    exit_loop = (dataSessionStart() != 0);
                }
            } else if (cmd == 3) {
                exit_loop = (locSessionStart() != 0);
            } else if (cmd == 4) {
                exit_loop = (locSessionStop() != 0);
            } else if (cmd == 5) {
                exit_loop = (dataSessionStart() != 0);
            } else if (cmd == 6) {
                exit_loop = (dataSessionStop() != 0);
            } else if (cmd == 7) {
                bVerboseMode = !bVerboseMode;
            } else if (cmd == 8) {
                executeTC1();
            } else if (cmd == 9) {
                bool tc1Pass = true;
                for (int i = 0; i < 100; ++i) {
                    printf("\n"
                           "############################################################\n"
                           "################## TC1_REPEAT_%03d_OF_100 ##################\n"
                           "############################################################\n",
                           i + 1);
                    tc1Pass = executeTC1();
                    if (!tc1Pass) {
                        printf("\n"
                               "############################################################\n"
                               "########### TC1_REPEAT_STOPPED_AT_ITERATION_%02d ###########\n"
                               "############################################################\n",
                               i + 1);
                        break;
                    }
                }
            } else if (cmd == 10) {
                executeTC2(TC_DEFAULT_ITERATIONS, TC_DEFAULT_TIMEOUT_SEC);
            } else if (cmd == 11) {
                executeTC3(TC_DEFAULT_ITERATIONS, TC_DEFAULT_TIMEOUT_SEC, 1000);
            } else if (cmd == 12) {
                executeTC4(TC_DEFAULT_TIMEOUT_SEC, 1000);
            } else if (cmd == 13) {
                executeTC5(TC_DEFAULT_TIMEOUT_SEC, 1000);
            } else if (cmd == 14) {
                executeTC6(TC_DEFAULT_TIMEOUT_SEC);
            } else if (cmd == 15) {
                executeTC7(TC_DEFAULT_TIMEOUT_SEC, 1000);
            } else if (cmd == 16) {
                executeAllTC(TC_DEFAULT_TIMEOUT_SEC, 1000,
                             TC_DEFAULT_ITERATIONS, false);
            }
        }
    }

    if (myIsession){
        myIsession->close();
        myIsession.reset();
    }

    // Explicitly destroy lookup before exiting main to ensure any
    // internal resources/threads it owns are cleaned up deterministically.
    lookup.~LocIsession();

    LOC_LOGd("Sensors Location Test completed - Exiting");
    return ret;
}
