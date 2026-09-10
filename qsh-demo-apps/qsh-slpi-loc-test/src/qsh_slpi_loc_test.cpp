/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

/*=============================================================================
  Include Files
  ===========================================================================*/
#include <stdbool.h>
#include <atomic>
#include <unistd.h>
#include "qsh_utils_suid_util.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <android/log.h>
#include <inttypes.h>
#include <unistd.h>
#include <time.h>
#include "ISession.h"
#include "SessionFactory.h"

#include "sns_std.pb.h"
#include "sns_std_sensor.pb.h"
#include "qsh_loc_test.pb.h"
#include "sns_client.pb.h"
#include "sns_suid.pb.h"
#include <loc_pla.h>
#include <loc_cfg.h>
#include <loc_log.h>
#include <log_util.h>
using namespace std;
using com::quic::sensinghub::session::V1_0::sessionFactory;

/*=============================================================================
  Macro Definitions
  ===========================================================================*/

#undef LOG_NDEBUG
#define LOG_NDEBUG 0

#undef LOG_TAG
#define LOG_TAG "QSH_SLPI_LOC_TEST"

#ifndef ARR_SIZE
#define ARR_SIZE(arr) (sizeof(arr)/sizeof(arr[0]))
#endif

#ifndef UNUSED_VAR
#define UNUSED_VAR(var) ((void)(var));
#endif

#define SENSOR_NAME "qsh_loc_test"

#define BUFFERSIZE              200
#define GNSS_MAX_GEOFENCES      30

typedef struct {
    uint32_t breach_type_mask;
    uint32_t responsiveness;
    uint32_t dwell_time;
    int32_t latitude;
    int32_t longitude;
    float radius;
} storedGeofences;

#define OPEN_REQUEST            0
#define LOCATION_START_REQUEST  1
#define LOCATION_STOP_REQUEST   2
#define DATA_START_REQUEST      3
#define DATA_STOP_REQUEST       4
#define QUIT_REQUEST            5

storedGeofences myGeofences[GNSS_MAX_GEOFENCES];
int myRequest = 0;
uint32_t myInterval = 0;
uint32_t myCount = 0;
uint32_t myTimeout = 0;

static unique_ptr<ISession> _qmiSession;
static suid mySuid;
static bool isInitialized = false;
static std::atomic<bool> test_completed(false);
static std::atomic<bool> test_passed(false);
static bool config_sent = false;
static void suid_cb(const std::string& datatype, const std::vector<suid>& suids);
static LocIsession lookup(suid_cb);

/*=============================================================================
  Data Type Definitions
  ===========================================================================*/

/**
 * Send an loc_test config request for the specified SUID.
 */
static void send_config_req(unique_ptr<ISession>& session, suid s_uid)
{
    string pb_req_msg_encoded;
    string loc_test_config_encoded;
    sns_client_request_msg pb_req_msg;
    qsh_loc_test_config loc_test_config;
    qsh_loc_test_geofence_specification* loc_test_spec[myCount];

    LOC_LOGd("Send config request, myInterval: %d ", myInterval);
    if (nullptr == session) {
        LOC_LOGe("session is nullptr!");
        return;
    }

    loc_test_config.set_loc_test_request((qsh_loc_test_request)myRequest);
    loc_test_config.set_interval(myInterval);

    for (uint32_t i = 0; i < myCount; i++) {
        loc_test_spec[i] = loc_test_config.add_specs();
        loc_test_spec[i]->clear_id();
        loc_test_spec[i]->set_breach_type_mask(myGeofences[i].breach_type_mask);
        loc_test_spec[i]->set_responsiveness(myGeofences[i].responsiveness);
        loc_test_spec[i]->set_dwell_time(myGeofences[i].dwell_time);
        loc_test_spec[i]->set_latitude(myGeofences[i].latitude);
        loc_test_spec[i]->set_longitude(myGeofences[i].longitude);
        loc_test_spec[i]->set_radius(myGeofences[i].radius);
    }

    loc_test_config.SerializeToString(&loc_test_config_encoded);

    pb_req_msg.set_msg_id(QSH_LOC_TEST_MSGID_QSH_LOC_TEST_CONFIG);
    sns_std_request* pStdReq = pb_req_msg.mutable_request();
    if (pStdReq) {
        pStdReq->set_payload(loc_test_config_encoded);
    } else {
        LOC_LOGe("mutable_request failed!");
        return;
    }
    sns_std_suid* pStdSuid = pb_req_msg.mutable_suid();
    if (pStdSuid) {
        pStdSuid->set_suid_high(s_uid.high);
        pStdSuid->set_suid_low(s_uid.low);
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
    session->sendRequest(s_uid, pb_req_msg_encoded);
    pb_req_msg.clear_request();
    pb_req_msg.clear_suid();
    pb_req_msg.clear_susp_config();
}

/**
* Event callback function, as registered with ssc_interface.
*/
static void event_cb(const uint8_t *data, size_t size, uint64_t ts) {
    sns_client_event_msg pb_event_msg;
    UNUSED_VAR(ts);

    LOC_LOGd("Received QMI indication with length %zu", size);

    if (nullptr == data) {
        LOC_LOGe("data is nullptr!");
        return;
    }

    pb_event_msg.ParseFromArray(data, size);
    for (int i = 0; i < pb_event_msg.events_size(); i++) {
        const sns_client_event_msg_sns_client_event &pb_event = pb_event_msg.events(i);
        LOC_LOGd("Event[%i] msg_id=%i, ts=%llu", i, pb_event.msg_id(),
                 (unsigned long long)pb_event.timestamp());

        if (SNS_STD_MSGID_SNS_STD_ERROR_EVENT == pb_event.msg_id()) {
            sns_std_error_event error;
            error.ParseFromString(pb_event.payload());

            LOC_LOGe("Received error event %i", error.error());
        }
        else if (SNS_STD_MSGID_SNS_STD_ATTR_EVENT == pb_event.msg_id()) {
            sns_std_attr_event attr_event;
            int32_t attr_id;

            attr_event.ParseFromString(pb_event.payload());
            attr_id = attr_event.attributes(0).attr_id();
            LOC_LOGd("Received attr_event attr_id %d", attr_id);
            printf("Received attr_event attr_id %d\n", attr_id);
            /* Only send config once per SUID, to avoid double-triggering. */
            if (!config_sent) {
                config_sent = true;
                send_config_req(_qmiSession, mySuid);
            } else {
                LOC_LOGd("config already sent, ignoring duplicate attr_event");
            }
        }
        else if (QSH_LOC_TEST_MSGID_QSH_LOC_TEST_ACK == pb_event.msg_id()) {
            qsh_loc_test_ack ack;
            if (!ack.ParseFromString(pb_event.payload()) || !ack.has_error()) {
                LOC_LOGe("Malformed QSH_LOC_TEST_ACK payload, treating as failure");
                printf("Malformed QSH_LOC_TEST_ACK payload\n");
                test_passed = false;
                test_completed = true;
                continue;
            }

            LOC_LOGd("Received QSH_LOC_TEST_ACK: error=%d", ack.error());
            printf("Received QSH_LOC_TEST_ACK: error=%d\n", ack.error());
            test_passed = !ack.error();
            test_completed = true;
        }
        else {
            LOC_LOGe("Received unknown message ID %i", pb_event.msg_id());
        }
    }
}


/**
* SUID callback as registered with suid_lookup.
*/
static void suid_cb(const std::string& datatype, const std::vector<suid>& suids) {
    LOC_LOGd("Received SUID event with length %zu", suids.size());
    if (suids.size() > 0) {
        mySuid = suids[0];
        /* create a new ISession for attribute query */
        unique_ptr<sessionFactory> factory = make_unique<sessionFactory>();
        if (nullptr == factory){
            printf("failed to create factory instance");
            exit(-1);
        }

        _qmiSession = unique_ptr<ISession>(factory->getSession());
        if (nullptr == _qmiSession){
            printf("failed to create session for attribute query");
            exit(-1);
        }

        /* open the _qmiSession session */
        int ret = _qmiSession->open();
        if (-1 == ret){
            printf("failed to open ISession for attribute query");
            LOC_LOGe("ISession open failed");
            _qmiSession->close();
            _qmiSession.reset();
            return;
        }

        /* set callbacks for the session for 'uid' */
        ret = _qmiSession->setCallBacks(mySuid, nullptr, nullptr, event_cb);
        if (0 != ret) {
            printf("failed to set callbacks for ISession");
            LOC_LOGe("setCallBacks failed: %d", ret);
            _qmiSession->close();
            _qmiSession.reset();
            return;
        }
        printf("\nrequesting attributes for - suid_low=%" PRIu64 " suid_high=%" PRIu64 "\n",
                mySuid.low, mySuid.high);
        lookup.getAttributes(_qmiSession, mySuid);

    } else {
        LOC_LOGe("%s sensor is not available", SENSOR_NAME);
        exit(-1);
    }
}

/**
 * Closes/releases the session before exiting.
 */
static void cleanup_and_exit(int code)
{
    if (_qmiSession) {
        _qmiSession->close();
        _qmiSession.reset();
    }
    exit(code);
}

/**
 * Maps a test name string to its qsh_loc_test_request value, or 0 if unknown.
 */
static int test_name_to_request(const char *name)
{
    if (0 == strcmp(name, "QSH_LOC_TEST_POSITION_MEAS_AND_CLK"))
        return QSH_LOC_TEST_POSITION_MEAS_AND_CLK;
    if (0 == strcmp(name, "QSH_LOC_TEST_MEAS_AND_CLK"))
        return QSH_LOC_TEST_MEAS_AND_CLK;
    if (0 == strcmp(name, "QSH_LOC_TEST_POSITION"))
        return QSH_LOC_TEST_POSITION;
    if (0 == strcmp(name, "QSH_LOC_TEST_GEOFENCE"))
        return QSH_LOC_TEST_GEOFENCE;
    return 0;
}

/**
 * Parses one --geofence "breach,responsiveness,dwell,lat,lon,radius"
 * value into myGeofences[k]. Returns true on success.
 */
static bool parse_cli_geofence(const char *value, uint32_t k)
{
    char copy[BUFFERSIZE];
    char *tmp = NULL;
    char *substr;
    uint32_t i = 0;

    strlcpy(copy, value, sizeof(copy));

    for (substr = strtok_r(copy, ",", &tmp);
         substr != NULL && i < 6;
         substr = strtok_r(NULL, ",", &tmp)) {
        switch (i) {
            case 0: myGeofences[k].breach_type_mask = atoi(substr); break;
            case 1: myGeofences[k].responsiveness = atoi(substr); break;
            case 2: myGeofences[k].dwell_time = atoi(substr); break;
            case 3: myGeofences[k].latitude = (int32_t)(atof(substr)*1e7); break;
            case 4: myGeofences[k].longitude = (int32_t)(atof(substr)*1e7); break;
            case 5: myGeofences[k].radius = atof(substr); break;
            default: break;
        }
        i++;
    }
    return (6 == i);
}

/**
 * Parses CLI-mode arguments into the same module-level variables file mode
 * populates. Returns false on a parse error (message already printed).
 */
static bool parse_cli_args(int argc, char *argv[])
{
    uint32_t k = 0;

    for (int argi = 1; argi < argc; argi++) {
        if (0 == strcmp(argv[argi], "--test") && argi + 1 < argc) {
            myRequest = test_name_to_request(argv[++argi]);
            if (0 == myRequest) {
                printf("CLI: unknown --test value '%s'\n", argv[argi]);
                return false;
            }
        } else if (0 == strcmp(argv[argi], "--interval") && argi + 1 < argc) {
            myInterval = atoi(argv[++argi]);
        } else if (0 == strcmp(argv[argi], "--timeout") && argi + 1 < argc) {
            myTimeout = atoi(argv[++argi]);
        } else if (0 == strcmp(argv[argi], "--geofence") && argi + 1 < argc) {
            if (k >= GNSS_MAX_GEOFENCES) {
                printf("CLI: max %d geofences exceeded, ignoring extra --geofence\n",
                       GNSS_MAX_GEOFENCES);
            } else if (!parse_cli_geofence(argv[++argi], k)) {
                printf("CLI: malformed --geofence value '%s' "
                       "(need breach,responsiveness,dwell,lat,lon,radius)\n", argv[argi]);
                return false;
            } else {
                k++;
            }
        } else if (0 == strcmp(argv[argi], "--help") || 0 == strcmp(argv[argi], "-h")) {
            continue;  // already handled before this function is called
        } else {
            printf("CLI: unknown argument '%s'\n", argv[argi]);
            return false;
        }
    }

    myCount = k;
    return true;
}

static void print_cli_usage() {
    printf("\nUsage: qsh_slpi_loc_test [--help | -h]\n"
           "       qsh_slpi_loc_test --test <NAME> [options]      (CLI mode)\n"
           "       qsh_slpi_loc_test                               (file mode, reads "
           "loc_test.txt)\n\n"
           "========================================================================\n"
           " OVERVIEW\n"
           "========================================================================\n\n"
           "Two ways to configure a test — pick whichever is more convenient:\n\n"
           "  CLI MODE   qsh_slpi_loc_test --test <NAME> [options]\n"
           "             Everything on one command line. No file to edit. Best for\n"
           "             quick manual runs and one-off checks.\n\n"
           "  FILE MODE  qsh_slpi_loc_test               (no arguments)\n"
           "             Reads exactly one test config from /vendor/etc/loc_test.txt\n"
           "             (fixed path). Best for scripted/automated regression runs\n"
           "             where the config is checked into a file.\n\n"
           "Both modes support the same 4 test cases and send the same legacy\n"
           "request format to the 'qsh_loc_test' sensor. --timeout is CLI-only\n"
           "and is enforced locally; it is not sent to the sensor.\n\n"
           "Exit code: 0 = PASS, -1 = FAIL / TIMEOUT / config error.\n\n"

           "------------------------------------------------------------------------\n\n"

           " QUICK INDEX — all 4 test cases\n"
           "------------------------------------------------------------------------\n"
           "    1  QSH_LOC_TEST_POSITION\n"
           "    2  QSH_LOC_TEST_MEAS_AND_CLK\n"
           "    3  QSH_LOC_TEST_POSITION_MEAS_AND_CLK\n"
           "    4  QSH_LOC_TEST_GEOFENCE\n\n"

           "------------------------------------------------------------------------\n\n"

           " CLI MODE — FLAG REFERENCE\n"
           "------------------------------------------------------------------------\n"
           "   --test <NAME>          Required. Exact name from the index above.\n"
           "   --interval <ms>        ms between fixes/measurements.\n"
           "   --timeout <sec>        CLI-only local max wait for the ACK. Optional;\n"
           "                          defaults to 60s and is not sent to the sensor.\n"
           "   --geofence "
           "\"<breach_type>,<responsiveness_ms>,<dwell_time_s>,<lat>,<lon>,<radius_m>\"\n"
           "                          One geofence per occurrence. Repeat the flag\n"
           "                          for each additional geofence (up to %d).\n\n"

           "========================================================================\n"
           " FILE MODE — ALL 4 TEST CASES  (/vendor/etc/loc_test.txt)\n"
           "========================================================================\n"
           "   Lines starting with '#' are comments. Uncomment exactly ONE test\n"
           "   block below. Line 1 selects the test by name; the following\n"
           "   line(s) supply its parameters.\n\n"

           "[1] QSH_LOC_TEST_POSITION — position fixes only\n"
           "      QSH_LOC_TEST_POSITION\n"
           "      2000\n\n"

           "[2] QSH_LOC_TEST_MEAS_AND_CLK — measurements + clock data only\n"
           "      QSH_LOC_TEST_MEAS_AND_CLK\n"
           "      4000\n\n"

           "[3] QSH_LOC_TEST_POSITION_MEAS_AND_CLK — both, chained on one session\n"
           "      QSH_LOC_TEST_POSITION_MEAS_AND_CLK\n"
           "      1000\n\n"

           "[4] QSH_LOC_TEST_GEOFENCE — geofence breach detection (up to %d geofences)\n"
           "    Fields per line: breach_type responsiveness_ms dwell_time_s lat lon radius_m\n"
           "      QSH_LOC_TEST_GEOFENCE\n"
           "         5               150             2           37.3394     -121.8939       5000\n"
           "         10              200             3           37.775      -122.4183       "
           "300\n\n"

           "========================================================================\n"
           " CLI MODE — ALL 4 TEST CASES  (--test <NAME> [options])\n"
           "========================================================================\n"
           "   Every test below is fully expressible on one command line — no file\n"
           "   to edit. See CLI MODE FLAG REFERENCE above for what each flag means.\n\n"

           "[1] QSH_LOC_TEST_POSITION — position fixes only\n"
           "      qsh_slpi_loc_test --test QSH_LOC_TEST_POSITION --interval 2000\n\n"

           "[2] QSH_LOC_TEST_MEAS_AND_CLK — measurements + clock data only\n"
           "      qsh_slpi_loc_test --test QSH_LOC_TEST_MEAS_AND_CLK --interval 4000\n\n"

           "[3] QSH_LOC_TEST_POSITION_MEAS_AND_CLK — both, chained on one session\n"
           "      qsh_slpi_loc_test --test QSH_LOC_TEST_POSITION_MEAS_AND_CLK --interval 1000\n\n"

           "[4] QSH_LOC_TEST_GEOFENCE — geofence breach detection (repeat --geofence, up to %d)\n"
           "      qsh_slpi_loc_test --test QSH_LOC_TEST_GEOFENCE \\\n"
           "        --geofence \"5,150,2,37.3394,-121.8939,5000\" \\\n"
           "        --geofence \"10,200,3,37.775,-122.4183,300\"\n\n"
           "    Single geofence, minimal form:\n"
           "      qsh_slpi_loc_test --test QSH_LOC_TEST_GEOFENCE \\\n"
           "        --geofence \"5,150,2,37.3394,-121.8939,5000\"\n\n"

           "========================================================================\n"
           " PARAMETER REFERENCE\n"
           "========================================================================\n\n"
           "   interval     ms between fixes/measurements. Required for every test\n"
           "                except GEOFENCE.\n"
           "   timeout      CLI-only seconds to wait for the ACK before FAIL.\n"
           "                Optional; defaults to 60s. It is never serialized into\n"
           "                the qsh_loc_test request.\n\n"
           "   Geofence breach_type values:\n"
           "      1  = ENTER              2  = EXIT\n"
           "      5  = ENTER + DWELL_IN   10 = EXIT + DWELL_OUT\n"
           "   Geofence responsiveness : ms (lower = more responsive, higher power)\n"
           "   Geofence dwell_time     : seconds\n"
           "   Geofence radius         : meters\n"
           "   Geofence lat / lon      : decimal degrees\n\n"

           "========================================================================\n"
           " EXIT STATUS\n"
           "========================================================================\n\n"
           "   0    test completed and PASSED (ACK received with error=false)\n"
           "   -1   test FAILED (ACK received with error=true), config/argument\n"
           "        error, or timed out\n\n"

           "========================================================================\n"
           " RUNNING ON DEVICE\n"
           "========================================================================\n\n"
           "   CLI mode (no file edit needed):\n"
           "     adb shell qsh_slpi_loc_test --test QSH_LOC_TEST_POSITION --interval 2000\n\n"
           "   File mode:\n"
           "     1. Edit /vendor/etc/loc_test.txt on the target (uncomment one test block)\n"
           "     2. adb shell qsh_slpi_loc_test\n\n"
           "   Watch progress either way:\n"
           "     adb logcat | grep QSH_SLPI_LOC_TEST\n\n"
           "========================================================================\n\n",
           GNSS_MAX_GEOFENCES, GNSS_MAX_GEOFENCES, GNSS_MAX_GEOFENCES);
}

int main(int argc, char *argv[]) {
    bool cli_mode = false;

    for (int argi = 1; argi < argc; argi++) {
        if (0 == strcmp(argv[argi], "--help") || 0 == strcmp(argv[argi], "-h")) {
            print_cli_usage();
            return 0;
        }
        if (0 == strcmp(argv[argi], "--test")) {
            cli_mode = true;
        }
    }

    int ret = -1;
    char buf[BUFFERSIZE], *gfStr;
    char* tmp = NULL;
    char* substr;
    uint32_t i = 0;
    uint32_t k = 0;
    FILE *gf_fp = NULL;
    const loc_param_s_type gps_conf_params[] = {};
    UTIL_READ_CONF(LOC_PATH_GPS_CONF, gps_conf_params);

    LOC_LOGd("Begin Location Test threadid = %ld", pthread_self());
    memset(myGeofences, 0, sizeof(myGeofences));
    k = 0;

    if (cli_mode) {
        if (!parse_cli_args(argc, argv)) {
            return -1;
        }
    } else if ((gf_fp = fopen("/vendor/etc/loc_test.txt", "r")) != NULL) {
        while (1) {
            gfStr = fgets(buf, BUFFERSIZE, gf_fp);
            if (NULL == gfStr) {
                break;
            } else if ('#' != gfStr[0]) {
                if (0 == myRequest) {
                    i = 0;
                    for (substr = strtok_r(gfStr, " ", &tmp);
                         substr != NULL;
                         substr = strtok_r(NULL, " ", &tmp)) {
                        if (0 == strncmp(substr, "QSH_LOC_TEST_POSITION_MEAS_AND_CLK",
                                         strlen("QSH_LOC_TEST_POSITION_MEAS_AND_CLK"))) {
                            myRequest = QSH_LOC_TEST_POSITION_MEAS_AND_CLK;
                            break;
                        }
                        if (0 == strncmp(substr, "QSH_LOC_TEST_MEAS_AND_CLK",
                                         strlen("QSH_LOC_TEST_MEAS_AND_CLK"))) {
                            myRequest = QSH_LOC_TEST_MEAS_AND_CLK;
                            break;
                        }
                        if (0 == strncmp(substr, "QSH_LOC_TEST_POSITION",
                                         strlen("QSH_LOC_TEST_POSITION"))) {
                            myRequest = QSH_LOC_TEST_POSITION;
                            break;
                        }
                        if (0 == strncmp(substr, "QSH_LOC_TEST_GEOFENCE",
                                        strlen("QSH_LOC_TEST_GEOFENCE"))) {
                            myRequest = QSH_LOC_TEST_GEOFENCE;
                            break;
                        }
                    }
                    continue;
                } else if (QSH_LOC_TEST_GEOFENCE != myRequest) {
                    // get the interval
                    substr = strtok_r(gfStr, " ", &tmp);
                    if (NULL != substr) {
                        myInterval = atoi(substr);
                    } else {
                        myInterval = 0;
                    }
                    break;
                } else {
                    if (k >= GNSS_MAX_GEOFENCES) {
                        LOC_LOGe("Max geofences (%d) exceeded, ignoring remaining geofences",
                                 GNSS_MAX_GEOFENCES);
                        break;
                    }
                    i = 0;
                    for (substr = strtok_r(gfStr, " ", &tmp);
                         substr != NULL;
                         substr = strtok_r(NULL, " ", &tmp)) {
                        switch (i) {
                            case 0:
                                myGeofences[k].breach_type_mask = atoi(substr);
                                break;
                            case 1:
                                myGeofences[k].responsiveness = atoi(substr);
                                break;
                            case 2:
                                myGeofences[k].dwell_time = atoi(substr);
                                break;
                            case 3:
                                myGeofences[k].latitude = (int32_t)(atof(substr)*1e7);
                                break;
                            case 4:
                                myGeofences[k].longitude = (int32_t)(atof(substr)*1e7);
                                break;
                            case 5:
                                myGeofences[k].radius = atof(substr);
                                break;
                            default:
                                break;
                        }
                        i++;
                        if (6 == i) {
                            break;
                        }
                    }
                    if (i) {
                        k++;
                    }
                }
            }
        }
        myCount = k;
        fclose(gf_fp);
    } else {
        LOC_LOGe("Cannot open loc_test.txt for read!");
        printf("Cannot open loc_test.txt for read!\n");
        return -1;
    }
    std::string sensorName = SENSOR_NAME;
    lookup.getSuid(sensorName);
    printf("myRequest = %d myInterval = %d myCount = %d myTimeout = %d\n",
           myRequest, myInterval, myCount, myTimeout);

    if (0 == myRequest) {
        printf("Error (must select an option), please re-configure!\n");
        cleanup_and_exit(-1);
    }

    bool requires_interval = (QSH_LOC_TEST_GEOFENCE != myRequest);

    if (requires_interval && 0 == myInterval) {
        printf("Error (interval must be non zero for this test), please re-configure!\n");
        cleanup_and_exit(-1);
    }

    bool is_geofence_test = (QSH_LOC_TEST_GEOFENCE == myRequest);

    if (is_geofence_test && 0 == myCount) {
        printf("Error (must have at least one geofence), please re-configure!\n");
        cleanup_and_exit(-1);
    }

    uint32_t timeout_seconds = myTimeout ? myTimeout : 60;

    time_t start_time = time(NULL);
    printf("Test started. Waiting for completion (timeout: %ds)...\n", timeout_seconds);

    while (true) {
        if (test_completed) {
            printf("Test completed: %s\n", test_passed ? "PASS" : "FAIL");
            ret = test_passed ? 0 : -1;
            break;
        }

        time_t elapsed = difftime(time(NULL), start_time);
        if (elapsed > (time_t)timeout_seconds) {
            printf("Test timeout after %ld seconds\n", elapsed);
            LOC_LOGe("Test timeout");
            ret = -1;
            break;
        }

        sleep(1);
    }

    if (_qmiSession) {
        _qmiSession->close();
        _qmiSession.reset();
    }

    return ret;
}
