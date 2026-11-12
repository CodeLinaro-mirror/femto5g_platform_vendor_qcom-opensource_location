/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
/*=============================================================================
  Include Files
  ===========================================================================*/
#include <qsh_geofence.pb.h>
#include <sns_client.pb.h>
#include <loc_pla.h>
#include <loc_cfg.h>
#include <loc_log.h>
#include <log_util.h>
#include <qsh_utils_suid_util.h>
#include <map>
#include <fcntl.h>
#include <sys/file.h>

/*=============================================================================
  Macro Definitions
  ===========================================================================*/
#undef LOG_NDEBUG
#define LOG_NDEBUG 0

#undef LOG_TAG
#define LOG_TAG "QSH_GEOFENCE_TEST"

#ifndef ARR_SIZE
#define ARR_SIZE(arr) (sizeof(arr)/sizeof(arr[0]))
#endif

#ifndef UNUSED_VAR
#define UNUSED_VAR(var) ((void)(var));
#endif

#define SENSOR_NAME "geofence"

#define OPEN_REQUEST            0
#define QUIT_REQUEST            10
#define BUFFERSIZE              200
#define GNSS_MAX_GEOFENCES      30

#define NO_OF_RETRIES 5

typedef enum {
    GEOFENCE_INACTIVE   = 0,
    GEOFENCE_ACTIVE     = 1,
    GEOFENCE_PAUSED     = 2,
    GEOFENCE_ALL        = 8
} geofenceMode;

typedef struct {
    int32_t latitude;
    int32_t longitude;
    float radius;
} qsh_geofence_data;

typedef struct {
    uint32_t breach_type_mask;
    uint32_t responsiveness;
    uint32_t dwell_time;
} qsh_geofence_option;

typedef struct {
    geofenceMode mode;
    uint32_t id;
    uint32_t breach_type_mask;
    uint32_t responsiveness;
    uint32_t dwell_time;
    int32_t latitude;
    int32_t longitude;
    float radius;
} storedGeofences;

storedGeofences myGeofences[GNSS_MAX_GEOFENCES];
uint32_t gf[GNSS_MAX_GEOFENCES];
qsh_geofence_option gfOptions[GNSS_MAX_GEOFENCES];

static unique_ptr<ISession>  myIsession = nullptr;
static suid mySuid;
static bool isInitialized = false;
static void suid_cb(const std::string& dataType, const std::vector<suid>& suids);
static LocIsession lookup(suid_cb);

// Timer related
pid_t pid;
int signum;
struct timespec timeout;
sigset_t newmask;
siginfo_t info;

// Set by stop_handler() to unblock the stay-resident wait loop used by
// CLI/file-batch mode so that a successfully added/modified/paused/resumed
// geofence is not torn down by an immediate session close (see bug: geofences
// getting auto-removed seconds after being added in USB-less mode).
static volatile sig_atomic_t g_stop_flag = 0;
static void stop_handler(int) { g_stop_flag = 1; }

// Installs SIGINT/SIGTERM handlers that set g_stop_flag so
// stayResidentUntilStopped() can be woken to close the session and exit.
// SIGHUP is ignored process-wide from main() instead of here, so a dropped
// adb/USB controlling terminal cannot kill this process in ANY mode
// (interactive, CLI, or batch), not just while resident.
static void arm_stay_resident_signals() {
    signal(SIGINT, stop_handler);
    signal(SIGTERM, stop_handler);
}

// Breach-event log file, used so breach events are still recoverable when
// running headless/USB-less (no live terminal to capture stdout).
//
// Multiple instances of this app can be alive at once (e.g. a resident
// "--add" session left running per the stay-resident fix, plus a later
// "--show"/"--remove" invocation), and they all share this one path. To
// start each independent test run with a fresh log without one instance
// truncating a file another instance is actively writing to, an exclusive
// non-blocking flock() is used as a "am I the only active writer right
// now" check: if the lock is acquired, this is the first/only instance
// currently logging, so the file is truncated; if another instance already
// holds the lock, this instance appends instead. The lock is held for the
// life of the FILE* and released (by the kernel) on fclose()/process exit,
// including on a kill -9, so a crashed instance cannot wedge future runs.
#define BREACH_LOG_PATH "/data/local/tmp/geofence_breach.log"
static FILE* breachLogFp = nullptr;
static int breachLogFd = -1;
static bool breachLogHasLock = false;

static void openBreachLog() {
    if (nullptr != breachLogFp) {
        return;
    }
    breachLogFd = open(BREACH_LOG_PATH, O_CREAT | O_WRONLY | O_APPEND, 0644);
    if (breachLogFd < 0) {
        LOC_LOGe("Failed to open %s for breach logging, errno=%d", BREACH_LOG_PATH, errno);
        return;
    }
    breachLogHasLock = (0 == flock(breachLogFd, LOCK_EX | LOCK_NB));
    if (breachLogHasLock) {
        /* No other instance is actively logging right now - start this
         * run's log fresh instead of appending to a stale previous log. */
        ftruncate(breachLogFd, 0);
    } else {
        LOC_LOGd("Breach log already in use by another instance; appending instead");
    }
    breachLogFp = fdopen(breachLogFd, "a");
    if (nullptr == breachLogFp) {
        LOC_LOGe("fdopen failed for breach log, errno=%d", errno);
        if (breachLogHasLock) {
            flock(breachLogFd, LOCK_UN);
        }
        close(breachLogFd);
        breachLogFd = -1;
        breachLogHasLock = false;
    }
}

static void closeBreachLog() {
    if (nullptr != breachLogFp) {
        fclose(breachLogFp);
        breachLogFp = nullptr;
        breachLogFd = -1;
        breachLogHasLock = false;
    }
}

/*=============================================================================
  Data Type Definitions
  ===========================================================================*/
// Define the enum for qshGeofenceStatus
typedef enum {
    SERVICE_UNKNOWN = 0,
    SERVICE_AVAILABLE = 1,
    SERVICE_UNAVAILABLE = 2,
} qshGeofenceStatus;

// Define a variable of type qshLocationStatus
static qshGeofenceStatus geoServiceStatus = SERVICE_UNKNOWN;

/*=============================================================================
  Static Function Definitions
  ===========================================================================*/

static void send_open_req();
static void send_close_req();
static int wait_for_ack(uint8_t request);
void loadGeofences();

// Function to print the menu based on geoServiceStatus
static void printMenu() {
    switch (geoServiceStatus) {
        case SERVICE_UNKNOWN:
        case SERVICE_AVAILABLE:
            printf("\n\n"
                   "1: show all geofences\n"
                   "2: show inactive geofence(s)\n"
                   "3: show active and paused geofence(s)\n"
                   "4: add geofence(s)\n"
                   "5: remove geofence(s)\n"
                   "6: modify geofence(s)\n"
                   "7: pause geofence(s)\n"
                   "8: resume geofence(s)\n"
                   "q: quit\n"
                   "\nEnter Command:");
            break;
        case SERVICE_UNAVAILABLE:
            printf("\n\n"
                   "qsh geofence sensor is unavailable!\n"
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
        return "QSH_GEOFENCE_MSGID_QSH_GEOFENCE_OPEN";
    case 513:
        return "QSH_GEOFENCE_MSGID_QSH_GEOFENCE_CLOSE";
    case 514:
        return "QSH_GEOFENCE_MSGID_QSH_GEOFENCE_UPDATE";
    case 768:
        return "QSH_GEOFENCE_MSGID_QSH_GEOFENCE_ACK";
    case 1024:
        return "QSH_GEOFENCE_MSGID_QSH_GEOFENCE_BREACH_EVENT";
    default:
        return "unsupprted MSGID";
    }
}

/* Decode a qsh_geofence_error_type value (see qsh_geofence.proto) into its name. */
static const char* geofence_error_string(uint32_t err) {
    switch (err) {
    case 0: return "SUCCESS";
    case 1: return "GENERAL_FAILURE";
    case 2: return "CALLBACK_MISSING";
    case 3: return "INVALID_PARAMETER";
    case 4: return "ID_EXISTS";
    case 5: return "ID_UNKNOWN";
    case 6: return "ALREADY_STARTED";
    case 7: return "NOT_INITIALIZED";
    case 8: return "GEOFENCES_AT_MAX";
    default: return "UNKNOWN_ERROR";
    }
}

/* Decode a qsh_geofence_flags_type bitmask (see qsh_geofence.proto) into a
 * comma-separated list of set flags, e.g. "HAS_LAT_LONG|HAS_ALTITUDE". */
static const char* geofence_flags_string(uint32_t flags, char* buf, size_t bufSize) {
    static const struct { uint32_t bit; const char* name; } kFlagNames[] = {
        { 0x00000001, "HAS_LAT_LONG" },
        { 0x00000002, "HAS_ALTITUDE" },
        { 0x00000004, "HAS_SPEED" },
        { 0x00000008, "HAS_BEARING" },
        { 0x00000010, "HAS_ACCURACY" },
    };
    buf[0] = '\0';
    for (size_t i = 0; i < ARR_SIZE(kFlagNames); i++) {
        if (flags & kFlagNames[i].bit) {
            if ('\0' != buf[0]) {
                strlcat(buf, "|", bufSize);
            }
            strlcat(buf, kFlagNames[i].name, bufSize);
        }
    }
    if ('\0' == buf[0]) {
        strlcpy(buf, "NONE", bufSize);
    }
    return buf;
}

#define GEOFENCE_BREACH_ENTER_BIT     0x00000001
#define GEOFENCE_BREACH_EXIT_BIT      0x00000002
#define GEOFENCE_BREACH_DWELL_IN_BIT  0x00000004
#define GEOFENCE_BREACH_DWELL_OUT_BIT 0x00000008
#define GEOFENCE_BREACH_MASK_ALL_BITS 0x0000000F

/* Per qsh_geofence.proto: breach_type_mask is a bitwise OR of ENTER_BIT,
 * EXIT_BIT, DWELL_IN_BIT, DWELL_OUT_BIT, and either ENTER_BIT or EXIT_BIT
 * MUST be on (a dwell-only subscription with no crossing bit is rejected by
 * the driver, since dwell reporting is layered on top of a crossing
 * subscription). Unknown bits are also rejected. */
static bool isValidBreachTypeMask(uint32_t mask) {
    return 0 != mask &&
           0 == (mask & ~(uint32_t)GEOFENCE_BREACH_MASK_ALL_BITS) &&
           0 != (mask & (GEOFENCE_BREACH_ENTER_BIT | GEOFENCE_BREACH_EXIT_BIT));
}

/* Decode a qsh_geofence_breach_type_mask bitmask (see qsh_geofence.proto)
 * into a readable string, e.g. "ENTER|DWELL_IN". */
static const char* geofence_breach_mask_string(uint32_t mask, char* buf, size_t bufSize) {
    static const struct { uint32_t bit; const char* name; } kMaskNames[] = {
        { GEOFENCE_BREACH_ENTER_BIT,     "ENTER" },
        { GEOFENCE_BREACH_EXIT_BIT,      "EXIT" },
        { GEOFENCE_BREACH_DWELL_IN_BIT,  "DWELL_IN" },
        { GEOFENCE_BREACH_DWELL_OUT_BIT, "DWELL_OUT" },
    };
    buf[0] = '\0';
    for (size_t i = 0; i < ARR_SIZE(kMaskNames); i++) {
        if (mask & kMaskNames[i].bit) {
            if ('\0' != buf[0]) {
                strlcat(buf, "|", bufSize);
            }
            strlcat(buf, kMaskNames[i].name, bufSize);
        }
    }
    if ('\0' == buf[0]) {
        strlcpy(buf, "NONE", bufSize);
    }
    return buf;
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
    pb_event_msg.ParseFromArray(data, size);
    for (int i = 0; i < pb_event_msg.events_size(); i++) {
        const sns_client_event_msg_sns_client_event &pb_event= pb_event_msg.events(i);
        LOC_LOGd("Event[%i] msg_id=%i, ts=%llu", i, pb_event.msg_id(),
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
        } else if (QSH_GEOFENCE_MSGID_QSH_GEOFENCE_ACK == pb_event.msg_id()) {
            qsh_geofence_ack ack;
            ack.ParseFromString(pb_event.payload());

            int i;
            bool error = ack.error();
            int command = ack.command();
            int subcommand = ack.subcommand();
            int idsSize = ack.ids_size();
            int errsSize = ack.errs_size();

            LOC_LOGd("Received geofence ack err=%d cmd=%d "
                     "version=0x%X subcommand=%d "
                     "idsSize=%d, errsSize=%d ",
                     error, command,
                     ack.version(), subcommand,
                     idsSize, errsSize);

            if (true == error && idsSize == errsSize) {
                sig_value.sival_int = 1;
                switch (command) {
                case QSH_GEOFENCE_MSGID_QSH_GEOFENCE_OPEN:
                    LOC_LOGd("Received ack for OPEN request");
                    break;
                case QSH_GEOFENCE_MSGID_QSH_GEOFENCE_UPDATE:
                    LOC_LOGd("Received ack for UPDATE request, subcommand=%d", subcommand);
                    switch (subcommand) {
                    case QSH_GEOFENCE_ADD:
                        for (i = 0; i < idsSize; i++) {
                            if (0 == ack.errs(i)) {
                                myGeofences[gf[i]].mode = GEOFENCE_ACTIVE;
                                myGeofences[gf[i]].id = ack.ids(i);
                            } else {
                                printf("Error %d (%s) received when adding geofence %d\n",
                                       ack.errs(i), geofence_error_string(ack.errs(i)), gf[i]);
                                LOC_LOGe("Error %d (%s) received when adding geofence %d",
                                         ack.errs(i), geofence_error_string(ack.errs(i)), gf[i]);
                            }
                        }
                        break;
                    case QSH_GEOFENCE_REMOVE:
                        for (i = 0; i < idsSize; i++) {
                            if (0 == ack.errs(i)) {
                                for (uint32_t j = 0; j < ARR_SIZE(myGeofences); j++) {
                                    if (ack.ids(i) == myGeofences[j].id) {
                                        myGeofences[j].mode = GEOFENCE_INACTIVE;
                                        myGeofences[j].id = 0;
                                    }
                                }
                            } else {
                                printf("Error %d (%s) received when removing geofence with id %d\n",
                                       ack.errs(i), geofence_error_string(ack.errs(i)), gf[i]);
                                LOC_LOGe("Error %d (%s) received when removing geofence with id %d",
                                         ack.errs(i), geofence_error_string(ack.errs(i)), gf[i]);
                            }
                        }
                        break;
                    case QSH_GEOFENCE_MODIFY:
                        for (i = 0; i < idsSize; i++) {
                            if (0 == ack.errs(i)) {
                                for (uint32_t j = 0; j < ARR_SIZE(myGeofences); j++) {
                                    if (ack.ids(i) == myGeofences[j].id) {
                                        /* Find the request index k whose target slot is j,
                                         * so the options applied are the ones entered for
                                         * THIS geofence rather than just whatever sits at ACK
                                         * position i. MPSS/M55 currently preserve request
                                         * order end-to-end, but that is not a documented API
                                         * contract, so correlate by id defensively instead of
                                         * trusting ACK position. */
                                        for (uint32_t k = 0; k < ARR_SIZE(gf); k++) {
                                            if (gf[k] == j) {
                                                myGeofences[j].breach_type_mask =
                                                        gfOptions[k].breach_type_mask;
                                                myGeofences[j].responsiveness =
                                                        gfOptions[k].responsiveness;
                                                myGeofences[j].dwell_time = gfOptions[k].dwell_time;
                                                break;
                                            }
                                        }
                                    }
                                }
                            } else {
                                printf("Error %d (%s) received when modfying geofence with id %d\n",
                                       ack.errs(i), geofence_error_string(ack.errs(i)), gf[i]);
                                LOC_LOGe("Error %d (%s) received when modfying geofence with id %d",
                                         ack.errs(i), geofence_error_string(ack.errs(i)), gf[i]);
                            }
                        }
                        break;
                    case QSH_GEOFENCE_PAUSE:
                        for (i = 0; i < idsSize; i++) {
                            if (0 == ack.errs(i)) {
                                for (uint32_t j = 0; j < ARR_SIZE(myGeofences); j++) {
                                    if (ack.ids(i) == myGeofences[j].id) {
                                        myGeofences[j].mode = GEOFENCE_PAUSED;
                                    }
                                }
                            } else {
                                printf("Error %d (%s) received when pausing geofence with id %d\n",
                                       ack.errs(i), geofence_error_string(ack.errs(i)), gf[i]);
                                LOC_LOGe("Error %d (%s) received when pausing geofence with id %d",
                                         ack.errs(i), geofence_error_string(ack.errs(i)), gf[i]);
                            }
                        }
                        break;
                    case QSH_GEOFENCE_RESUME:
                        for (i = 0; i < idsSize; i++) {
                            if (0 == ack.errs(i)) {
                                for (uint32_t j = 0; j < ARR_SIZE(myGeofences); j++) {
                                    if (ack.ids(i) == myGeofences[j].id) {
                                        myGeofences[j].mode = GEOFENCE_ACTIVE;
                                    }
                                }
                            } else {
                                printf("Error %d (%s) received when resuming geofence with id %d\n",
                                       ack.errs(i), geofence_error_string(ack.errs(i)), gf[i]);
                                LOC_LOGe("Error %d (%s) received when resuming geofence with id %d",
                                        ack.errs(i), geofence_error_string(ack.errs(i)), gf[i]);
                             }
                        }
                        break;
                    default:
                        LOC_LOGe("Received ack for unknown subcommand");
                        break;
                    }
                    break;
                case QSH_GEOFENCE_MSGID_QSH_GEOFENCE_CLOSE:
                    LOC_LOGd("Received ack for CLOSE request");
                    break;
                default:
                    LOC_LOGe("Received ack for unknown request");
                    break;
                }
            } else {
                sig_value.sival_int = 2;
                LOC_LOGe("Received NACK for request or idsSize != errsSize");
            }
            sigqueue(pid, signum, sig_value);
        } else if (QSH_GEOFENCE_MSGID_QSH_GEOFENCE_BREACH_EVENT == pb_event.msg_id()) {
            qsh_geofence_breach_event breach;
            breach.ParseFromString(pb_event.payload());

            int idsSize = breach.ids_size();
            char* breachString[] = { "ENTER", "EXIT", "ENTER & DWELL IN", "EXIT & DWELL OUT" };
            int breachType = (int)breach.breach_type();
            const char* breachTypeStr = (breachType >= 0 &&
                                         (size_t)breachType < ARR_SIZE(breachString))
                                        ? breachString[breachType] : "UNKNOWN";

            printf("Received geofence breach event!\n");
            LOC_LOGd("breach ids_size = %d", idsSize);
            openBreachLog();
            if (nullptr != breachLogFp) {
                fprintf(breachLogFp, "Received geofence breach event!\n");
            }

            for (int i = 0; i < idsSize; i++) {
                for (int j=0; j< GNSS_MAX_GEOFENCES; ++j) {
                    if (myGeofences[j].id == breach.ids(i)) {
                        printf("Geofence ids[%d]=%d\n", i, j);
                        LOC_LOGd("Geofence ids[%d]=%d", i, j);
                        if (nullptr != breachLogFp) {
                            fprintf(breachLogFp, "Geofence ids[%d]=%d\n", i, j);
                        }
                        break;
                    }
                }
            }
            printf("location_timestamp=%" PRIu64" \n", breach.location_timestamp());
            LOC_LOGd("location_timestamp=%" PRIu64,
                     breach.location_timestamp());
            if (nullptr != breachLogFp) {
                fprintf(breachLogFp, "location_timestamp=%" PRIu64 "\n",
                        breach.location_timestamp());
            }

            printf("latitude=%.5f longitude=%.5f altitude=%.2f\n",
                    breach.latitude() / 1e7,
                    breach.longitude() / 1e7,
                    breach.altitude());
            LOC_LOGd("latitude=%.5f longitude=%.5f altitude=%.2f",
                     breach.latitude() / 1e7,
                     breach.longitude() / 1e7,
                     breach.altitude());
            if (nullptr != breachLogFp) {
                fprintf(breachLogFp, "latitude=%.5f longitude=%.5f altitude=%.2f\n",
                        breach.latitude() / 1e7, breach.longitude() / 1e7, breach.altitude());
            }

            printf("speed=%.2f bearing=%.2f accuracy=%.2f\n",
                    breach.speed(),
                    breach.bearing(),
                    breach.accuracy());
            LOC_LOGd("speed=%.2f bearing=%.2f accuracy=%.2f",
                     breach.speed(),
                     breach.bearing(),
                     breach.accuracy());
            if (nullptr != breachLogFp) {
                fprintf(breachLogFp, "speed=%.2f bearing=%.2f accuracy=%.2f\n",
                        breach.speed(), breach.bearing(), breach.accuracy());
            }

            char flagsStrBuf[128];
            geofence_flags_string(breach.flags(), flagsStrBuf, sizeof(flagsStrBuf));
            printf("flags=0x%x (%s) breach_type=%s\n", breach.flags(), flagsStrBuf, breachTypeStr);
            LOC_LOGd("flags=0x%x (%s) breach_type=%s", breach.flags(), flagsStrBuf, breachTypeStr);
            if (nullptr != breachLogFp) {
                fprintf(breachLogFp, "flags=0x%x (%s) breach_type=%s\n\n",
                        breach.flags(), flagsStrBuf, breachTypeStr);
                fflush(breachLogFp);
            }

            printf("\n");

        } else {
            LOC_LOGd("Unsupprted message ID");
        }
    }
}

/**
 * SUID callback as registered with LocIsession.
 */
static void suid_cb(const std::string& datatype, const std::vector<suid>& suids) {
    LOC_LOGd("Received SUID event with length %zu", suids.size());
    qshGeofenceStatus prevStatus = geoServiceStatus;

    if (suids.size() > 0) {
        mySuid = suids[0];
        // create a new ISession which listens to the event_cb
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
            printf("ADSP SSR occured");
            if (error == com::quic::sensinghub::session::V1_0::ISession::RESET) {
                printf("\nPress ENTER to show the menu\n");
                loadGeofences();
                isInitialized = false;
            }
        };
        // set event_cb for the myIsession for mySuid
        ret = myIsession->setCallBacks(mySuid, nullptr, error_cb, event_cb);
        if (0 == ret) {
            LOC_LOGd("requesting attributes for - suid_low=%" PRIu64 " suid_high=%" PRIu64 "\n",
                    mySuid.low, mySuid.high);
            lookup.getAttributes(myIsession, mySuid);
            geoServiceStatus = SERVICE_AVAILABLE;
        } else {
            LOC_LOGe("set event CallBacks failed");
            geoServiceStatus = SERVICE_UNAVAILABLE;
        }
    } else {
        LOC_LOGe("%s sensor is not available", SENSOR_NAME);
        geoServiceStatus = SERVICE_UNAVAILABLE;
    }
    if (prevStatus != geoServiceStatus && prevStatus != SERVICE_UNKNOWN) {
        if (SERVICE_UNAVAILABLE == geoServiceStatus) {
            printf("\n%s sensor is not available", SENSOR_NAME);
            loadGeofences();
            isInitialized = false;
        }
        if (SERVICE_AVAILABLE == geoServiceStatus) {
            printf("\n%s sensor is available", SENSOR_NAME);
        }
        printf("\nPress ENTER to show the menu\n");
    }
}

static int wait_for_ack(uint8_t request) {
    int ret = -1;
    sigset_t oldmask;

    pthread_sigmask(SIG_BLOCK, &newmask, &oldmask);
    LOC_LOGd("Wait for ack request=%d pid=%d EAGAIN=%d EINTR=%d",
             request, pid, EAGAIN, EINTR);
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
            LOC_LOGd("Got signal from ACK ret=%d errno=%d sival_int=%d",
                     ret, errno, info.si_value.sival_int);
            if (2 == info.si_value.sival_int) {
                ret = -2;
                sleep(2);
            }
            break;
        }
    }
    pthread_sigmask(SIG_SETMASK, &oldmask, NULL);
    return ret;
}

static void send_close_req() {
    string pb_req_msg_encoded;
    sns_client_request_msg pb_req_msg;

    LOC_LOGd("Send geofence close request");

    if (nullptr == myIsession) {
        LOC_LOGe("myIsession is nullptr!");
        return;
    }

    pb_req_msg.set_msg_id(QSH_GEOFENCE_MSGID_QSH_GEOFENCE_CLOSE);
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

static void send_update_req(
                            uint32_t request, uint32_t count) {
    string pb_req_msg_encoded;
    string geofence_update_encoded;
    sns_client_request_msg pb_req_msg;
    qsh_geofence_update geofence_update;
    qsh_geofence_specification* geofence_spec[count];

    LOC_LOGd("Send geofence update request");

    if (nullptr == myIsession) {
        LOC_LOGe("myIsession is nullptr!");
        return;
    }

    geofence_update.set_geofence_subcommand((qsh_geofence_subcommand)request);

    for (uint32_t i = 0; i < count; i++) {
        geofence_spec[i] = geofence_update.add_specs();
        switch (request) {
        case QSH_GEOFENCE_ADD:
            geofence_spec[i]->set_breach_type_mask(myGeofences[gf[i]].breach_type_mask);
            geofence_spec[i]->set_responsiveness(myGeofences[gf[i]].responsiveness);
            geofence_spec[i]->set_dwell_time(myGeofences[gf[i]].dwell_time);
            geofence_spec[i]->set_latitude(myGeofences[gf[i]].latitude);
            geofence_spec[i]->set_longitude(myGeofences[gf[i]].longitude);
            geofence_spec[i]->set_radius(myGeofences[gf[i]].radius);
            break;
        case QSH_GEOFENCE_REMOVE:
        case QSH_GEOFENCE_PAUSE:
        case QSH_GEOFENCE_RESUME:
            geofence_spec[i]->set_id(myGeofences[gf[i]].id);
            break;
        case QSH_GEOFENCE_MODIFY:
            geofence_spec[i]->set_id(myGeofences[gf[i]].id);
            geofence_spec[i]->set_breach_type_mask(myGeofences[gf[i]].breach_type_mask);
            geofence_spec[i]->set_responsiveness(myGeofences[gf[i]].responsiveness);
            geofence_spec[i]->set_dwell_time(myGeofences[gf[i]].dwell_time);
            break;
        default:
            LOC_LOGw("Invalid request = %d", request);
        }
    }

    geofence_update.SerializeToString(&geofence_update_encoded);

    pb_req_msg.set_msg_id(QSH_GEOFENCE_MSGID_QSH_GEOFENCE_UPDATE);
    sns_std_request* pStdReq = pb_req_msg.mutable_request();
    if (pStdReq) {
        pStdReq->set_payload(geofence_update_encoded);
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

static void send_open_req() {
    string pb_req_msg_encoded;
    string geofence_open_encoded;
    sns_client_request_msg pb_req_msg;
    qsh_geofence_open geofence_open;

    LOC_LOGd("Send geofence open request");

    if (nullptr == myIsession) {
        LOC_LOGe("session is nullptr!");
        return;
    }

    geofence_open.set_version(0x01000000);
    geofence_open.SerializeToString(&geofence_open_encoded);

    pb_req_msg.set_msg_id(QSH_GEOFENCE_MSGID_QSH_GEOFENCE_OPEN);
    sns_std_request* pStdReq = pb_req_msg.mutable_request();
    if (pStdReq) {
        pStdReq->set_payload(geofence_open_encoded);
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

int test_gf_start(uint32_t request, uint32_t count) {
    int ret = -1;
    int retries;

    LOC_LOGd("test_gf_start");

    if (geoServiceStatus != SERVICE_AVAILABLE) {
        LOC_LOGd("No action for geoServiceStatus %d", geoServiceStatus);
        return 0;
    }

    if (!isInitialized) {
        for (retries = 0; retries < NO_OF_RETRIES && ret <= 0; retries++) {
            send_open_req();
            ret = wait_for_ack(OPEN_REQUEST);
        }
        if (ret < 0) {
            LOC_LOGw("Did not receive ACK for OPEN_REQUEST after %d tries! Give up!",
                     NO_OF_RETRIES);
            goto bail;
        }
        isInitialized = true;
    }

    switch (request) {
    case QSH_GEOFENCE_ADD:
    case QSH_GEOFENCE_REMOVE:
    case QSH_GEOFENCE_MODIFY:
    case QSH_GEOFENCE_PAUSE:
    case QSH_GEOFENCE_RESUME:
        ret = -1;
        if (0 != count) {
            for (retries = 0; retries < NO_OF_RETRIES && ret <= 0; retries++) {
                send_update_req(request, count);
                ret = wait_for_ack(request);
            }
            if (ret < 0) {
                LOC_LOGw("Did not receive ACK for %d after %d tries! Give up!",
                         request, NO_OF_RETRIES);
                goto bail;
            }

        } else {
            LOC_LOGe("Count has to be > 0!");
        }
        break;

    case QUIT_REQUEST:
        for (retries = 0; retries < NO_OF_RETRIES && ret <= 0; retries++) {
            send_close_req();
            ret = wait_for_ack(QUIT_REQUEST);
        }
        if (ret < 0) {
            LOC_LOGw("Did not receive ACK for QUIT_REQUEST after %d tries! Give up!",
                     NO_OF_RETRIES);
            goto bail;
        }
        ret = 0;
        goto bail;
        break;

    default:
        goto bail;
        break;
    }
    return 0;

bail:
    isInitialized = false;
    LOC_LOGd("Bye bye");
    if (-1 == ret) {
        send_close_req();
    }
    return ret;
}

void printGeofences(uint8_t mode_mask) {
    char* statusString[] = { "Inactive", "Active", "Paused" };

    printf("  #   status  ID   latitude   longitude    radius \
           breach responsiveness dwell_time\n");
    for (uint32_t i = 0; i < ARR_SIZE(myGeofences); i++) {
        if (GEOFENCE_ALL == mode_mask ||
            (GEOFENCE_INACTIVE == mode_mask && GEOFENCE_INACTIVE == myGeofences[i].mode) ||
            ((GEOFENCE_ACTIVE | GEOFENCE_PAUSED) == mode_mask &&
                GEOFENCE_INACTIVE != myGeofences[i].mode)) {

            char* statusStr = "Invalid";
            char breachMaskBuf[64];
            if (myGeofences[i].mode < ARR_SIZE(statusString)) {
                statusStr = statusString[myGeofences[i].mode];
            } else {
                printf("Invalid mode %d\n", myGeofences[i].mode);
            }
            const char* breachMaskStr =
                    geofence_breach_mask_string(myGeofences[i].breach_type_mask,
                                                 breachMaskBuf, sizeof(breachMaskBuf));

            printf("%*d %*s %*d %*d %*d %*.2f %*s %*d %*d\n",
                   3, i, 8, statusStr, 3, myGeofences[i].id,
                   10, myGeofences[i].latitude, 11, myGeofences[i].longitude,
                   9, myGeofences[i].radius,
                   17, breachMaskStr,
                   14, myGeofences[i].responsiveness, 10, myGeofences[i].dwell_time);
        }
    }
}

uint32_t getGfEntries(uint32_t request) {
    uint32_t count = 0;
    uint32_t i = 0;
    uint32_t j = 0;
    char buf[BUFFERSIZE], *gfStr;
    char* tmp = NULL;
    char* substr;

    do {
        memset(gf, 0, sizeof(gf));
        switch (request) {
        case QSH_GEOFENCE_ADD:
            printf("Input geofences # (Inactive, ID = 0) to add (e.g. 0 2 5):");
            break;
        case QSH_GEOFENCE_REMOVE:
            printf("Input geofences # (Active or Paused, ID non 0) to remove (e.g. 0 2 5):");
            break;
        case QSH_GEOFENCE_MODIFY:
            printf("Input geofences # (Active, ID non 0) to modify (e.g. 5 1 3):");
            break;
        case QSH_GEOFENCE_PAUSE:
            printf("Input geofences # (Active, ID non 0) to pause (e.g. 5 1 3):");
            break;
        case QSH_GEOFENCE_RESUME:
            printf("Input geofences # (Paused, ID non 0) to resume (e.g. 5 1 3):");
            break;
        default:
            break;
        }
        gfStr = fgets(buf, 100, stdin);
        i = 0;
        for (substr = strtok_r(gfStr, " ", &tmp);
            substr != NULL;
            substr = strtok_r(NULL, " ", &tmp)) {
            gf[i++] = atoi(substr);
        }
        count = 0;
        // validating the entries, making sure the requested number of GFs is not 0
        for (j = 0; j < i; j++) {
            if (gf[j] >= ARR_SIZE(myGeofences) || gf[j] < 0) {
                printf("Selected geofence (# %d) is not in the database!\n", gf[j]);
                return 0;
            } else {
                switch (request) {
                case QSH_GEOFENCE_ADD:
                    if (GEOFENCE_INACTIVE == myGeofences[gf[j]].mode) {
                        gf[count] = gf[j];
                        count++;
                    } else {
                        printf("Selected geofence (# %d) to add is not Inactive!\n", gf[j]);
                        return 0;
                    }
                    break;
                case QSH_GEOFENCE_REMOVE:
                    if (GEOFENCE_INACTIVE != myGeofences[gf[j]].mode) {
                        gf[count] = gf[j];
                        count++;
                    } else {
                        printf("Selected geofence (# %d) to remove is Inactive!\n", gf[j]);
                        return 0;
                    }
                    break;
                case QSH_GEOFENCE_MODIFY:
                    if (GEOFENCE_ACTIVE == myGeofences[gf[j]].mode) {
                        gf[count] = gf[j];
                        count++;
                    } else {
                        printf("Selected geofence (# %d) to modify is not Active!\n", gf[j]);
                        return 0;
                    }
                    break;
                case QSH_GEOFENCE_PAUSE:
                    if (GEOFENCE_ACTIVE == myGeofences[gf[j]].mode) {
                        gf[count] = gf[j];
                        count++;
                    } else {
                        printf("Selected geofence (# %d) to remove is not Active!\n", gf[j]);
                        return 0;
                    }
                    break;
                case QSH_GEOFENCE_RESUME:
                    if (GEOFENCE_PAUSED == myGeofences[gf[j]].mode) {
                        gf[count] = gf[j];
                        count++;
                    } else {
                        printf("Selected geofence (# %d) to resume is not Paused!\n", gf[j]);
                        return 0;
                    }
                    break;
                default:
                    break;
                }
            }
        }
    } while (0 == count);

    if (QSH_GEOFENCE_MODIFY == request) {
        for (j = 0; j < count; j++) {
            uint32_t newBreachMask = 0, newResponsiveness = 0, newDwellTime = 0;
            while (true) {
                printf("Input new options for GF with # %d (e.g. 1 200 5):", gf[j]);
                gfStr = fgets(buf, 100, stdin);
                int k = 0;
                newBreachMask = 0;
                newResponsiveness = 0;
                newDwellTime = 0;
                for (substr = strtok_r(gfStr, " ", &tmp);
                    substr != NULL;
                    substr = strtok_r(NULL, " ", &tmp)) {
                    switch (k) {
                    case 0:
                        newBreachMask = atoi(substr);
                        break;
                    case 1:
                        newResponsiveness = atoi(substr);
                        break;
                    case 2:
                        newDwellTime = atoi(substr);
                        break;
                    }
                    k++;
                }
                if (k < 3) {
                    printf("Error: need 3 values (breach_mask responsiveness dwell_time)\n");
                    continue;
                }
                if (!isValidBreachTypeMask(newBreachMask)) {
                    printf("Error: invalid breach_mask %u\n", newBreachMask);
                    continue;
                }
                break;
            }
            /* Only commit once a fully valid set of 3 values has been parsed,
             * so a partial/invalid entry can never leave gfOptions[j] holding
             * stale values from a previous, unrelated modify call. */
            gfOptions[j].breach_type_mask = newBreachMask;
            gfOptions[j].responsiveness = newResponsiveness;
            gfOptions[j].dwell_time = newDwellTime;
        }
    }

    for (j = 0; j < count; j++) {
        printf("#[%d] = %d\n", j, gf[j]);
    }
    return count;
}

void loadGeofences() {
    FILE *gf_fp = NULL;
    char buf[BUFFERSIZE], *gfStr;
    char* tmp = NULL;
    char* substr;
    uint32_t i = 0;
    uint32_t k = 0;
    memset(myGeofences, 0, sizeof(myGeofences));
    if ((gf_fp = fopen("/vendor/etc/geofences.txt", "r")) != NULL) {
        while (1) {
            gfStr = fgets(buf, BUFFERSIZE, gf_fp);
            if (NULL == gfStr) {
                break;
            } else if ('#' != gfStr[0]) {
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
                myGeofences[k].mode = GEOFENCE_INACTIVE;
                myGeofences[k].id = 0;
                k++;
                if (GNSS_MAX_GEOFENCES == k) {
                    break;
                }
            }
        }
        fclose(gf_fp);
    } else {
        LOC_LOGe("Cannot open geofences.txt for read!");
    }
}

/*=============================================================================
  File-Based Batch Mode and CLI Mode Support
  ===========================================================================*/

/**
 * Poll until the geofence service becomes available or the timeout expires.
 * Returns true if SERVICE_AVAILABLE, false on timeout.
 */
static bool waitForServiceAvailable(int timeoutSec) {
    if (timeoutSec <= 0) {
        return (geoServiceStatus == SERVICE_AVAILABLE);
    }
    /* Guard against signed integer overflow when computing iteration count */
    int iterations = (timeoutSec <= INT_MAX / 10) ? timeoutSec * 10 : INT_MAX;
    for (int i = 0; i < iterations; i++) {
        if (geoServiceStatus == SERVICE_AVAILABLE) {
            return true;
        }
        usleep(100000); /* 100 ms */
    }
    return (geoServiceStatus == SERVICE_AVAILABLE);
}

/**
 * Blocks the calling process until SIGINT/SIGTERM is received, keeping the
 * SNS session (and thus the geofence(s) just added/modified/paused/resumed)
 * open. Closing the session immediately after a successful operation causes
 * the SNS Client Manager to tear down the sensor instance on disconnect,
 * which deletes the geofence(s) on the modem side - this keeps the process
 * (and its session) alive so that does not happen.
 */
static void stayResidentUntilStopped() {
    arm_stay_resident_signals();
    printf("\nGeofence(s) armed; session kept open so they are not auto-removed.\n"
           "PID=%d - send SIGTERM/SIGINT (e.g. 'kill -15 %d') to close the "
           "session and exit.\n", getpid(), getpid());
    fflush(stdout);
    while (!g_stop_flag) {
        pause();
    }
}

/**
 * Print comprehensive usage / help text covering all three modes of operation.
 */
static void print_cli_usage() {
    printf("\nUsage: qsh_geofence_test [OPTIONS]\n\n"
           "========================================================================\n"
           " REQUIRED FILES\n"
           "========================================================================\n\n"
           "  1) Geofence database (used by ALL modes):\n"
           "       /vendor/etc/geofences.txt\n"
           "     This file is pre-installed on the device. It defines up to 30\n"
           "     geofence slots (indexed 0-29) that the test app operates on.\n"
           "     Format (one geofence per non-comment line):\n"
           "       breach_type  responsiveness_ms  dwell_time_sec  latitude  longitude  radius_m\n"
           "     breach_type is a bitwise OR of ENTER=1/EXIT=2/DWELL_IN=4/DWELL_OUT=8;\n"
           "     ENTER or EXIT must be set, e.g. 1=ENTER 2=EXIT 3=ENTER+EXIT\n"
           "     5=ENTER+DWELL_IN 10=EXIT+DWELL_OUT 15=ALL\n\n"
           "  2) Batch command config (only for FILE-BASED BATCH MODE):\n"
           "       /vendor/etc/geofence_test.txt\n"
           "     This file is NOT pre-installed. Push it before using batch mode:\n"
           "       adb push geofence_test.txt /vendor/etc/geofence_test.txt\n"
           "     See FILE-BASED BATCH MODE section below for the format.\n\n"
           "  3) Breach event log (written by ALL modes, no setup needed):\n"
           "       " BREACH_LOG_PATH "\n"
           "     Every breach event is appended here (in addition to stdout),\n"
           "     so events are still recoverable when running headless/USB-less\n"
           "     with no live terminal attached. Each independent test run\n"
           "     starts this log fresh; if a resident instance (see IMPORTANT\n"
           "     notes below) is already logging, a second instance appends\n"
           "     instead of erasing it.\n\n"
           "========================================================================\n"
           " MODES OF OPERATION\n"
           "========================================================================\n\n"

           "1) INTERACTIVE MENU MODE  (no arguments)\n"
           "   Launch with no arguments to enter the interactive terminal menu.\n\n"
           "   Menu options:\n"
           "     1  Show all geofences (local state)\n"
           "     2  Show inactive geofences\n"
           "     3  Show active and paused geofences\n"
           "     4  Add geofence(s)    - select INACTIVE slots by index\n"
           "     5  Remove geofence(s) - select ACTIVE or PAUSED slots by index\n"
           "     6  Modify geofence(s) - select ACTIVE slots, enter new options\n"
           "     7  Pause geofence(s)  - select ACTIVE slots by index\n"
           "     8  Resume geofence(s) - select PAUSED slots by index\n"
           "     q  Quit cleanly (sends CLOSE to driver)\n\n"
           "   Example:\n"
           "     qsh_geofence_test\n\n"

           "------------------------------------------------------------------------\n\n"

           "2) FILE-BASED BATCH MODE  (<key>  or  -ALL-)\n"
           "   Triggered when exactly one argument is passed and it does NOT start\n"
           "   with '--'. The argument is either a named test key or the special\n"
           "   token '-ALL-'.\n\n"
           "   HOW IT WORKS (step by step):\n"
           "   a) The app starts, discovers the geofence sensor (SUID lookup) and\n"
           "      loads the geofence slot database from /vendor/etc/geofences.txt.\n"
           "      This gives the app up to 30 geofence slots (indexed 0-29), each\n"
           "      pre-configured with lat/lon/radius/breach options. All slots start\n"
           "      in INACTIVE state (not yet registered with the driver).\n"
           "   b) The app waits up to 5 seconds for the geofence sensor service to\n"
           "      become available. If the service does not appear, the app exits.\n"
           "   c) The app opens /vendor/etc/geofence_test.txt and parses all entries.\n"
           "      Each non-comment line has the form:  key = command,arg1,arg2,...\n"
           "   d) If the argument is a named key (e.g. TC_ADD_BASIC):\n"
           "        - The app finds that single entry and executes its command.\n"
           "        - Only that one command runs; all others are ignored.\n"
           "   e) If the argument is '-ALL-':\n"
           "        - Every entry in the file is executed in the exact order it\n"
           "          appears in the file, one after another.\n"
           "        - State is preserved across commands: a geofence added by\n"
           "          TC_ADD will be ACTIVE when TC_PAUSE runs next, and so on.\n"
           "          This allows you to build multi-step test sequences.\n"
           "   f) After all commands finish, the app automatically sends a CLOSE\n"
           "      request to the driver and exits cleanly - UNLESS the batch armed\n"
           "      at least one geofence (add/modify/pause/resume) and never removed\n"
           "      one. In that case the app stays resident (see IMPORTANT below).\n\n"
           "   IMPORTANT (USB-less / headless testing): closing the SNS session\n"
           "   (CLOSE, or simply exiting the process) tears down every geofence\n"
           "   armed under that session. If your batch only adds/modifies/pauses/\n"
           "   resumes geofences and never removes them, the app will block after\n"
           "   the batch completes, keeping the session (and geofences) alive.\n"
           "   Run it in the background for headless use, e.g.:\n"
           "     nohup qsh_geofence_test -ALL- &\n"
           "   Stop it (and remove its geofences) with:\n"
           "     kill -15 <pid>\n"
           "   A batch that ends with a 'remove' entry closes and exits normally.\n\n"
           "   IMPORTANT: Push the config file first:\n"
           "     adb push geofence_test.txt /vendor/etc/geofence_test.txt\n\n"
           "   Config file format (one entry per line, # = comment):\n"
           "     <key> = <command>,<arg1>,<arg2>,...\n\n"
           "   Commands and arguments:\n"
           "     add,<idx1>,<idx2>,...\n"
           "         Add geofences by 0-based index. Slots must be INACTIVE.\n"
           "     remove,<idx1>,<idx2>,...\n"
           "         Remove geofences. Slots must be ACTIVE or PAUSED.\n"
           "     modify,<idx>,<breach_mask>,<responsiveness_ms>,<dwell_sec>\n"
           "         Modify one geofence. Slot must be ACTIVE.\n"
           "         breach_mask: bitwise OR of ENTER=1/EXIT=2/DWELL_IN=4/DWELL_OUT=8;\n"
           "         ENTER or EXIT must be set, e.g. 3=ENTER+EXIT 5=ENTER+DWELL_IN\n"
           "         10=EXIT+DWELL_OUT 15=ALL\n"
           "     pause,<idx1>,<idx2>,...\n"
           "         Pause geofences. Slots must be ACTIVE.\n"
           "     resume,<idx1>,<idx2>,...\n"
           "         Resume geofences. Slots must be PAUSED.\n"
           "     show_all\n"
           "         Print all geofence slots and their current state.\n"
           "     show_inactive\n"
           "         Print only INACTIVE geofence slots.\n"
           "     show_active\n"
           "         Print ACTIVE and PAUSED geofence slots.\n"
           "     sleep,<seconds>\n"
           "         Wait N seconds before executing the next command.\n\n"
           "   Invocation examples:\n"
           "     # Run a single named test entry\n"
           "     qsh_geofence_test TC_ADD_BASIC\n\n"
           "     # Run all entries in the file in order\n"
           "     qsh_geofence_test -ALL-\n\n"
           "   ---- Sample /vendor/etc/geofence_test.txt ----\n\n"
           "   # --- TC1: Basic add and show ---\n"
           "   # Add geofence slots 0, 1, 2 (must be INACTIVE in geofences.txt)\n"
           "   TC1_ADD             = add,0,1,2\n"
           "   # Print all slots to confirm they are now ACTIVE\n"
           "   TC1_SHOW            = show_all\n\n"
           "   # --- TC2: Wait and observe breach events ---\n"
           "   # Add slot 0, wait 30 s for a breach, then remove\n"
           "   TC2_ADD             = add,0\n"
           "   TC2_WAIT            = sleep,30\n"
           "   TC2_REMOVE          = remove,0\n\n"
           "   # --- TC3: Pause and resume ---\n"
           "   # Add slots 0 and 1, pause slot 0, resume it after 10 s\n"
           "   TC3_ADD             = add,0,1\n"
           "   TC3_SHOW_BEFORE     = show_all\n"
           "   TC3_PAUSE           = pause,0\n"
           "   TC3_SHOW_PAUSED     = show_all\n"
           "   TC3_WAIT            = sleep,10\n"
           "   TC3_RESUME          = resume,0\n"
           "   TC3_SHOW_RESUMED    = show_all\n"
           "   TC3_REMOVE          = remove,0,1\n\n"
           "   # --- TC4: Modify options ---\n"
           "   # Add slot 2, change it to EXIT breach with 500 ms responsiveness\n"
           "   TC4_ADD             = add,2\n"
           "   TC4_MODIFY          = modify,2,2,500,3\n"
           "   TC4_SHOW            = show_active\n"
           "   TC4_REMOVE          = remove,2\n\n"
           "   # --- TC5: Full lifecycle (add -> modify -> pause -> resume -> remove) ---\n"
           "   TC5_SHOW_INIT       = show_inactive\n"
           "   TC5_ADD             = add,0,1,2\n"
           "   TC5_WAIT1           = sleep,5\n"
           "   TC5_MODIFY_GF0      = modify,0,1,200,5\n"
           "   TC5_MODIFY_GF1      = modify,1,10,300,2\n"
           "   TC5_PAUSE_GF2       = pause,2\n"
           "   TC5_SHOW_MID        = show_all\n"
           "   TC5_WAIT2           = sleep,10\n"
           "   TC5_RESUME_GF2      = resume,2\n"
           "   TC5_SHOW_FINAL      = show_active\n"
           "   TC5_REMOVE          = remove,0,1,2\n\n"
           "   # --- TC6: Multi-geofence add/remove ---\n"
           "   # Add 5 geofences at once, wait, then remove them all\n"
           "   TC6_ADD             = add,0,1,2,3,4\n"
           "   TC6_SHOW            = show_active\n"
           "   TC6_WAIT            = sleep,20\n"
           "   TC6_REMOVE          = remove,0,1,2,3,4\n"
           "   # -----------------------------------------------\n\n"

           "------------------------------------------------------------------------\n\n"

           "3) CLI SINGLE-SHOT MODE  (--<flag> [args])\n"
           "   Pass at least one argument starting with '--' for non-interactive use.\n"
           "   Useful for scripting and ADB shell one-liners.\n\n"
           "   Operations (pick one):\n"
           "     --add    <idx1,idx2,...>   Add geofences (slots must be INACTIVE)\n"
           "     --remove <idx1,idx2,...>   Remove geofences (ACTIVE or PAUSED)\n"
           "     --modify <idx>             Modify one geofence (must be ACTIVE)\n"
           "                                Requires: --breach --responsiveness --dwell\n"
           "     --pause  <idx1,idx2,...>   Pause geofences (must be ACTIVE)\n"
           "     --resume <idx1,idx2,...>   Resume geofences (must be PAUSED)\n"
           "     --show   <all|inactive|active>  Print geofence table (no driver needed)\n"
           "     --quit                     Send CLOSE to driver and exit\n"
           "     --help / -h                Show this help text\n\n"
           "   IMPORTANT (USB-less / headless testing): --add/--modify/--pause/\n"
           "   --resume keep the process running (blocked, session open) after a\n"
           "   successful operation, printing its PID. This is required because\n"
           "   closing the session (or the process simply exiting) tears down\n"
           "   every geofence armed under that session. Run these in the\n"
           "   background for headless use, e.g.:\n"
           "     nohup qsh_geofence_test --add 0,1,2 &\n"
           "   Stop it (and remove its geofences) with:\n"
           "     kill -15 <pid>\n"
           "   --remove and --quit close the session and exit immediately, as before.\n\n"
           "   Parameters for --modify:\n"
           "     --breach        <mask>       Breach type mask (bitwise OR of\n"
           "                                  ENTER=1/EXIT=2/DWELL_IN=4/DWELL_OUT=8;\n"
           "                                  ENTER or EXIT must be set), e.g.\n"
           "                                  3=ENTER+EXIT 5=ENTER+DWELL_IN\n"
           "                                  10=EXIT+DWELL_OUT 15=ALL\n"
           "     --responsiveness <ms>        Responsiveness in milliseconds\n"
           "     --dwell          <sec>       Dwell time in seconds\n\n"
           "   Examples:\n"
           "     # Add geofences at slots 0, 1, 2\n"
           "     qsh_geofence_test --add 0,1,2\n\n"
           "     # Remove geofences at slots 0 and 1\n"
           "     qsh_geofence_test --remove 0,1\n\n"
           "     # Modify geofence slot 0: ENTER breach, 200ms responsiveness, 5s dwell\n"
           "     qsh_geofence_test --modify 0 --breach 1 --responsiveness 200 --dwell 5\n\n"
           "     # Pause geofences at slots 1 and 2\n"
           "     qsh_geofence_test --pause 1,2\n\n"
           "     # Resume geofence at slot 1\n"
           "     qsh_geofence_test --resume 1\n\n"
           "     # Show all geofences (reads local state, no driver communication)\n"
           "     qsh_geofence_test --show all\n\n"
           "     # Show only inactive geofences\n"
           "     qsh_geofence_test --show inactive\n\n"
           "     # Show active and paused geofences\n"
           "     qsh_geofence_test --show active\n\n"
           "     # Send CLOSE and exit\n"
           "     qsh_geofence_test --quit\n\n"
           "========================================================================\n"
           " NOTES: BREACH_TYPE_MASK VALID/INVALID COMBINATIONS\n"
           "========================================================================\n\n"
           "   breach_type_mask (used in geofences.txt, 'modify' batch command, and\n"
           "   --breach) is a bitwise OR of:\n"
           "     ENTER=1  EXIT=2  DWELL_IN=4  DWELL_OUT=8\n"
           "   Rule: ENTER or EXIT MUST be set. Dwell bits alone are invalid because\n"
           "   dwell reporting is layered on top of a crossing subscription.\n"
           "   Values above 15 (unknown bits) are also invalid.\n\n");
    printf("   %-5s  %-30s  %s\n", "Value", "Bits", "Valid?");
    printf("   %-5s  %-30s  %s\n", "-----", "------------------------------", "-------");
    static const struct { uint32_t value; const char* bits; } kMaskTable[] = {
        {  0, "(none)" },
        {  1, "ENTER" },
        {  2, "EXIT" },
        {  3, "ENTER+EXIT" },
        {  4, "DWELL_IN" },
        {  5, "ENTER+DWELL_IN" },
        {  6, "EXIT+DWELL_IN" },
        {  7, "ENTER+EXIT+DWELL_IN" },
        {  8, "DWELL_OUT" },
        {  9, "ENTER+DWELL_OUT" },
        { 10, "EXIT+DWELL_OUT" },
        { 11, "ENTER+EXIT+DWELL_OUT" },
        { 12, "DWELL_IN+DWELL_OUT" },
        { 13, "ENTER+DWELL_IN+DWELL_OUT" },
        { 14, "EXIT+DWELL_IN+DWELL_OUT" },
        { 15, "ENTER+EXIT+DWELL_IN+DWELL_OUT" },
    };
    for (size_t i = 0; i < ARR_SIZE(kMaskTable); i++) {
        printf("   %-5u  %-30s  %s\n", kMaskTable[i].value, kMaskTable[i].bits,
               isValidBreachTypeMask(kMaskTable[i].value) ? "valid" :
                       "INVALID (no ENTER/EXIT bit)");
    }
    printf("\n========================================================================\n\n");
}

/**
 * Parse a comma-separated string of geofence indices (e.g. "0,1,2") into the
 * global gf[] array, validating each index against the requested operation.
 * Returns the number of valid indices, or 0 on any validation error.
 */
static uint32_t parseGfIndices(const char* str, uint32_t request) {
    uint32_t count = 0;
    char buf[BUFFERSIZE];
    char* tmp = NULL;
    char* substr;

    if (NULL == str || '\0' == str[0]) {
        printf("Error: no geofence indices provided\n");
        return 0;
    }

    strlcpy(buf, str, sizeof(buf));

    memset(gf, 0, sizeof(gf));

    for (substr = strtok_r(buf, ",", &tmp);
         substr != NULL && count < ARR_SIZE(gf);
         substr = strtok_r(NULL, ",", &tmp)) {
        int idx = atoi(substr);
        if (idx < 0 || (uint32_t)idx >= ARR_SIZE(myGeofences)) {
            printf("Error: geofence index %d is out of range (valid: 0-%zu)\n",
                   idx, ARR_SIZE(myGeofences) - 1);
            return 0;
        }
        uint32_t uidx = (uint32_t)idx;
        switch (request) {
        case QSH_GEOFENCE_ADD:
            if (GEOFENCE_INACTIVE != myGeofences[uidx].mode) {
                printf("Error: geofence #%u is not INACTIVE (cannot add)\n", uidx);
                return 0;
            }
            break;
        case QSH_GEOFENCE_REMOVE:
            if (GEOFENCE_INACTIVE == myGeofences[uidx].mode) {
                printf("Error: geofence #%u is INACTIVE (cannot remove)\n", uidx);
                return 0;
            }
            break;
        case QSH_GEOFENCE_MODIFY:
            if (GEOFENCE_ACTIVE != myGeofences[uidx].mode) {
                printf("Error: geofence #%u is not ACTIVE (cannot modify)\n", uidx);
                return 0;
            }
            break;
        case QSH_GEOFENCE_PAUSE:
            if (GEOFENCE_ACTIVE != myGeofences[uidx].mode) {
                printf("Error: geofence #%u is not ACTIVE (cannot pause)\n", uidx);
                return 0;
            }
            break;
        case QSH_GEOFENCE_RESUME:
            if (GEOFENCE_PAUSED != myGeofences[uidx].mode) {
                printf("Error: geofence #%u is not PAUSED (cannot resume)\n", uidx);
                return 0;
            }
            break;
        default:
            break;
        }
        gf[count++] = uidx;
    }

    if (0 == count) {
        printf("Error: no valid geofence indices found in '%s'\n", str);
    }
    return count;
}

/**
 * Execute a single geofence command.
 * Used by both file-based batch mode and CLI single-shot mode.
 *
 * cmd  : command string (add / remove / modify / pause / resume /
 *                        show_all / show_inactive / show_active / sleep)
 * args : comma-separated argument string (may be empty for show_* commands)
 *
 * Returns 0 on success, negative on failure.
 */
static int executeGfCommand(const char* cmd, const char* args) {
    int ret = 0;
    uint32_t count = 0;

    if (NULL == cmd) {
        return -1;
    }

    if (strcmp(cmd, "add") == 0) {
        count = parseGfIndices(args, QSH_GEOFENCE_ADD);
        if (count > 0) {
            ret = test_gf_start(QSH_GEOFENCE_ADD, count);
            printf("add: %s\n", (0 == ret) ? "success" : "failed");
        } else {
            ret = -1;
        }

    } else if (strcmp(cmd, "remove") == 0) {
        count = parseGfIndices(args, QSH_GEOFENCE_REMOVE);
        if (count > 0) {
            ret = test_gf_start(QSH_GEOFENCE_REMOVE, count);
            printf("remove: %s\n", (0 == ret) ? "success" : "failed");
        } else {
            ret = -1;
        }

    } else if (strcmp(cmd, "modify") == 0) {
        /*
         * args format: "<gf_idx>,<breach_mask>,<responsiveness_ms>,<dwell_sec>"
         * e.g.         "0,1,200,5"
         */
        char buf[BUFFERSIZE];
        char* tmp = NULL;
        char* tok;
        int k = 0;
        uint32_t gf_idx = 0;
        uint32_t breach_mask = 0, responsiveness = 0, dwell_time = 0;

        if (NULL == args || '\0' == args[0]) {
            printf("modify: missing arguments (need idx,breach_mask,responsiveness,dwell)\n");
            return -1;
        }
        strlcpy(buf, args, sizeof(buf));

        for (tok = strtok_r(buf, ",", &tmp); tok != NULL; tok = strtok_r(NULL, ",", &tmp)) {
            switch (k) {
            case 0: gf_idx       = (uint32_t)atoi(tok); break;
            case 1: breach_mask  = (uint32_t)atoi(tok); break;
            case 2: responsiveness = (uint32_t)atoi(tok); break;
            case 3: dwell_time   = (uint32_t)atoi(tok); break;
            default: break;
            }
            k++;
        }
        if (k < 4) {
            printf("modify: invalid args '%s' (need idx,breach_mask,responsiveness,dwell)\n",
                   args);
            return -1;
        }
        if (gf_idx >= ARR_SIZE(myGeofences)) {
            printf("modify: geofence index %u out of range (valid: 0-%zu)\n",
                   gf_idx, ARR_SIZE(myGeofences) - 1);
            return -1;
        }
        if (GEOFENCE_ACTIVE != myGeofences[gf_idx].mode) {
            printf("modify: geofence #%u is not ACTIVE\n", gf_idx);
            return -1;
        }
        if (!isValidBreachTypeMask(breach_mask)) {
            printf("modify: invalid breach_mask %u (must be a bitwise OR of "
                   "ENTER=1/EXIT=2/DWELL_IN=4/DWELL_OUT=8, with ENTER or EXIT set)\n",
                   breach_mask);
            return -1;
        }

        /*
         * Update myGeofences with the new values so that send_update_req()
         * picks them up correctly (it reads from myGeofences[gf[i]]).
         * Also populate gfOptions[0] for consistency with the ACK handler.
         */
        myGeofences[gf_idx].breach_type_mask = breach_mask;
        myGeofences[gf_idx].responsiveness   = responsiveness;
        myGeofences[gf_idx].dwell_time        = dwell_time;
        gfOptions[0].breach_type_mask = breach_mask;
        gfOptions[0].responsiveness   = responsiveness;
        gfOptions[0].dwell_time        = dwell_time;
        gf[0] = gf_idx;

        ret = test_gf_start(QSH_GEOFENCE_MODIFY, 1);
        printf("modify: %s\n", (0 == ret) ? "success" : "failed");

    } else if (strcmp(cmd, "pause") == 0) {
        count = parseGfIndices(args, QSH_GEOFENCE_PAUSE);
        if (count > 0) {
            ret = test_gf_start(QSH_GEOFENCE_PAUSE, count);
            printf("pause: %s\n", (0 == ret) ? "success" : "failed");
        } else {
            ret = -1;
        }

    } else if (strcmp(cmd, "resume") == 0) {
        count = parseGfIndices(args, QSH_GEOFENCE_RESUME);
        if (count > 0) {
            ret = test_gf_start(QSH_GEOFENCE_RESUME, count);
            printf("resume: %s\n", (0 == ret) ? "success" : "failed");
        } else {
            ret = -1;
        }

    } else if (strcmp(cmd, "show_all") == 0) {
        printGeofences(GEOFENCE_ALL);

    } else if (strcmp(cmd, "show_inactive") == 0) {
        printGeofences(GEOFENCE_INACTIVE);

    } else if (strcmp(cmd, "show_active") == 0) {
        printGeofences(GEOFENCE_ACTIVE | GEOFENCE_PAUSED);

    } else if (strcmp(cmd, "sleep") == 0) {
        int secs = (NULL != args && '\0' != args[0]) ? atoi(args) : 0;
        if (secs > 0) {
            printf("sleep: sleeping for %d second(s)...\n", secs);
            sleep((unsigned int)secs);
        } else {
            printf("sleep: invalid duration '%s'\n", args ? args : "");
            ret = -1;
        }

    } else {
        printf("Error: unknown command '%s'\n", cmd);
        ret = -1;
    }

    return ret;
}

/**
 * File-based batch mode entry point.
 *
 * Reads /vendor/etc/geofence_test.txt and executes either the single entry
 * matching inputKey, or all entries in file order when inputKey is "-ALL-".
 *
 * File format (one entry per non-comment line):
 *   <key> = <command>,<arg1>,<arg2>,...
 *
 * After all commands are executed a CLOSE is sent to the driver.
 */
static int loadReqFromFile(const std::string& inputKey) {
    FILE *fp = NULL;
    char line[512];
    std::map<std::string, std::pair<std::string, std::string>> data;
    std::vector<std::string> order;
    int ret = 0;

    if ((fp = fopen("/vendor/etc/geofence_test.txt", "r")) == NULL) {
        printf("Cannot open /vendor/etc/geofence_test.txt\n");
        printf("Please push the file first:\n");
        printf("  adb push geofence_test.txt /vendor/etc/geofence_test.txt\n");
        printf("Run 'qsh_geofence_test --help' for the file format.\n");
        return -1;
    }

    while (fgets(line, (int)sizeof(line), fp)) {
        /* Skip comment and blank lines */
        if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') {
            continue;
        }

        char* eq = strchr(line, '=');
        if (NULL == eq) {
            continue;
        }

        /* Extract and trim key */
        char keyBuf[64] = {0};
        int keyLen = (int)(eq - line);
        if (keyLen <= 0 || keyLen >= (int)sizeof(keyBuf)) {
            continue;
        }
        strlcpy(keyBuf, line, (size_t)(keyLen + 1));
        /* trim trailing whitespace */
        char* kp = keyBuf + strlen(keyBuf) - 1;
        while (kp >= keyBuf && (*kp == ' ' || *kp == '\t')) {
            *kp-- = '\0';
        }
        /* trim leading whitespace */
        char* keyStart = keyBuf;
        while (*keyStart == ' ' || *keyStart == '\t') {
            keyStart++;
        }
        if ('\0' == *keyStart) {
            continue;
        }

        /* Extract and trim value (after '=') */
        char valBuf[448] = {0};
        strlcpy(valBuf, eq + 1, sizeof(valBuf));
        /* trim leading whitespace */
        char* vp = valBuf;
        while (*vp == ' ' || *vp == '\t') {
            vp++;
        }
        /* trim trailing whitespace / newline */
        char* ve = vp + strlen(vp) - 1;
        while (ve >= vp && (*ve == ' ' || *ve == '\t' || *ve == '\n' || *ve == '\r')) {
            *ve-- = '\0';
        }
        if ('\0' == *vp) {
            continue;
        }

        /* Split value into command and args on the first comma */
        std::string cmdStr, argsStr;
        char* comma = strchr(vp, ',');
        if (comma) {
            cmdStr  = std::string(vp, (size_t)(comma - vp));
            argsStr = std::string(comma + 1);
        } else {
            cmdStr  = std::string(vp);
            argsStr = "";
        }

        std::string skey(keyStart);
        if (data.find(skey) == data.end()) {
            data[skey] = std::make_pair(cmdStr, argsStr);
            order.push_back(skey);
        } else {
            printf("[FILE-BATCH] Warning: duplicate key '%s' ignored\n", skey.c_str());
        }
    }
    fclose(fp);

    bool hasDestructiveOp = false;
    bool hasArmingOp = false;

    if (inputKey == "-ALL-") {
        for (const auto& key : order) {
            auto it = data.find(key);
            if (it != data.end()) {
                printf("\n[FILE-BATCH] Executing key='%s' cmd='%s' args='%s'\n",
                       key.c_str(),
                       it->second.first.c_str(),
                       it->second.second.c_str());
                int cmdRet = executeGfCommand(it->second.first.c_str(), it->second.second.c_str());
                if (0 == cmdRet && it->second.first == "remove") {
                    hasDestructiveOp = true;
                } else if (0 == cmdRet && (it->second.first == "add" ||
                           it->second.first == "modify" ||
                           it->second.first == "pause" ||
                           it->second.first == "resume")) {
                    hasArmingOp = true;
                }
            }
        }
    } else if (data.find(inputKey) != data.end()) {
        auto& entry = data[inputKey];
        printf("\n[FILE-BATCH] Executing key='%s' cmd='%s' args='%s'\n",
               inputKey.c_str(), entry.first.c_str(), entry.second.c_str());
        int cmdRet = executeGfCommand(entry.first.c_str(), entry.second.c_str());
        if (0 == cmdRet && entry.first == "remove") {
            hasDestructiveOp = true;
        } else if (0 == cmdRet && (entry.first == "add" ||
                   entry.first == "modify" ||
                   entry.first == "pause" ||
                   entry.first == "resume")) {
            hasArmingOp = true;
        }
    } else {
        printf("Error: test key '%s' not found in /vendor/etc/geofence_test.txt\n",
               inputKey.c_str());
        ret = -1;
    }

    /* Only send CLOSE if at least one command was successfully dispatched.
     * If the batch only armed geofences (add/modify/pause/resume) and never
     * removed any, stay resident instead of closing so the just-armed
     * geofence(s) are not torn down by the session disconnect. */
    if (0 == ret) {
        if (hasArmingOp && !hasDestructiveOp) {
            stayResidentUntilStopped();
        }
        test_gf_start(QUIT_REQUEST, 0);
    }
    return ret;
}

int main(int argc, char *argv[]) {

    int ret = -1;
    int ret2 = -1;
    char buf[BUFFERSIZE], *p;
    int exit_loop = 0;
    uint32_t newCount = 0;

    /* Ignore SIGHUP for the whole process lifetime, not just while blocked in
     * stayResidentUntilStopped(). On a USB-serial/adb-shell console, a USB
     * disconnect hangs up the controlling terminal and the kernel sends
     * SIGHUP to the foreground process; left at its default disposition that
     * kills this process, which drops the SNS session and triggers the same
     * auto-delete-on-disconnect teardown this app exists to avoid - in
     * INTERACTIVE MENU MODE this used to happen even though CLI/batch mode
     * was already covered via arm_stay_resident_signals(). Also ignore
     * SIGPIPE so a write to a now-gone stdout (same USB disconnect) does not
     * default-terminate the process either. */
    signal(SIGHUP, SIG_IGN);
    signal(SIGPIPE, SIG_IGN);

    pid = getpid();
    signum = SIGUSR2;
    timeout.tv_sec = 10;
    timeout.tv_nsec = 0;
    sigemptyset(&newmask);
    ret2 = sigaddset(&newmask, signum);
    sigprocmask(SIG_BLOCK, &newmask, NULL);

    LOC_LOGd("after sigaddset ret2=%d , errno=%d, signum=%d", ret2, errno, signum);
    pthread_sigmask(SIG_BLOCK, &newmask, NULL);
    sigfillset(&newmask);
    UTIL_READ_CONF_DEFAULT(LOC_PATH_GPS_CONF);

    LOC_LOGd("Begin Geofence Test threadid = %ld", pthread_self());
    std::string sensorName = SENSOR_NAME;
    lookup.getSuid(sensorName);
    loadGeofences();
    openBreachLog();

    /*
     * Determine mode of operation:
     *   CLI mode   : argc >= 2 and argv[1] starts with "--"
     *   File mode  : argc == 2 and argv[1] does NOT start with "--"
     *   Interactive: argc == 1
     */
    /* Handle -h / --help before the mode dispatch to avoid argv[1][1] OOB
     * access on a single-character argument and to ensure -h is not
     * misrouted into file-batch mode. */
    if (argc >= 2 && strcmp(argv[1], "-h") == 0) {
        print_cli_usage();
        return 0;
    }
    /* CLI mode: argv[1] starts with "--" (length >= 2 guaranteed by the
     * '\0' check, so argv[1][1] is safe to read). */
    bool cli_mode = (argc >= 2 && argv[1][0] == '-' &&
                     argv[1][1] != '\0' && argv[1][1] == '-');

    if (cli_mode) {
        /* ------------------------------------------------------------------ */
        /* CLI SINGLE-SHOT MODE                                                */
        /* ------------------------------------------------------------------ */
        int     cli_gf_op        = -1;   /* QSH_GEOFENCE_* or QUIT_REQUEST   */
        bool    cli_show_op      = false;
        char    cli_indices[BUFFERSIZE] = {0};
        char    cli_show_arg[16]        = "all";
        uint32_t cli_gf_idx      = 0;
        uint32_t cli_breach      = 1;
        uint32_t cli_responsiveness = 200;
        uint32_t cli_dwell       = 5;

        for (int i = 1; i < argc; i++) {
            if (strcmp(argv[i], "--add") == 0 && i + 1 < argc) {
                cli_gf_op = QSH_GEOFENCE_ADD;
                strlcpy(cli_indices, argv[++i], sizeof(cli_indices));
            } else if (strcmp(argv[i], "--remove") == 0 && i + 1 < argc) {
                cli_gf_op = QSH_GEOFENCE_REMOVE;
                strlcpy(cli_indices, argv[++i], sizeof(cli_indices));
            } else if (strcmp(argv[i], "--modify") == 0 && i + 1 < argc) {
                cli_gf_op = QSH_GEOFENCE_MODIFY;
                cli_gf_idx = (uint32_t)atoi(argv[++i]);
            } else if (strcmp(argv[i], "--breach") == 0 && i + 1 < argc) {
                cli_breach = (uint32_t)atoi(argv[++i]);
            } else if (strcmp(argv[i], "--responsiveness") == 0 && i + 1 < argc) {
                cli_responsiveness = (uint32_t)atoi(argv[++i]);
            } else if (strcmp(argv[i], "--dwell") == 0 && i + 1 < argc) {
                cli_dwell = (uint32_t)atoi(argv[++i]);
            } else if (strcmp(argv[i], "--pause") == 0 && i + 1 < argc) {
                cli_gf_op = QSH_GEOFENCE_PAUSE;
                strlcpy(cli_indices, argv[++i], sizeof(cli_indices));
            } else if (strcmp(argv[i], "--resume") == 0 && i + 1 < argc) {
                cli_gf_op = QSH_GEOFENCE_RESUME;
                strlcpy(cli_indices, argv[++i], sizeof(cli_indices));
            } else if (strcmp(argv[i], "--show") == 0 && i + 1 < argc) {
                cli_show_op = true;
                strlcpy(cli_show_arg, argv[++i], sizeof(cli_show_arg));
            } else if (strcmp(argv[i], "--quit") == 0) {
                cli_gf_op = QUIT_REQUEST;
            } else if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
                print_cli_usage();
                exit_loop = 1;
                goto cli_done;
            } else {
                printf("CLI: unknown argument '%s' (ignored)\n", argv[i]);
            }
        }

        if (!cli_show_op && cli_gf_op == -1) {
            printf("CLI: no operation specified.\n");
            print_cli_usage();
            ret = -1;
            exit_loop = 1;
            goto cli_done;
        }

        /* --show does not require driver communication */
        if (cli_show_op) {
            if (strcmp(cli_show_arg, "inactive") == 0) {
                printGeofences(GEOFENCE_INACTIVE);
            } else if (strcmp(cli_show_arg, "active") == 0) {
                printGeofences(GEOFENCE_ACTIVE | GEOFENCE_PAUSED);
            } else {
                printGeofences(GEOFENCE_ALL);
            }
        }

        if (cli_gf_op != -1) {
            if (cli_gf_op != QUIT_REQUEST) {
                /* Wait up to 5 s for the geofence service to become available */
                if (!waitForServiceAvailable(5)) {
                    printf("CLI: geofence service not available after 5s\n");
                    ret = -1;
                    goto cli_done;
                }
            }

            if (cli_gf_op == QUIT_REQUEST) {
                test_gf_start(QUIT_REQUEST, 0);
                ret = 0;
            } else if (cli_gf_op == QSH_GEOFENCE_MODIFY) {
                char modifyArgs[BUFFERSIZE];
                snprintf(modifyArgs, sizeof(modifyArgs), "%u,%u,%u,%u",
                         cli_gf_idx, cli_breach, cli_responsiveness, cli_dwell);
                ret = executeGfCommand("modify", modifyArgs);
                if (0 == ret) {
                    stayResidentUntilStopped();
                }
                test_gf_start(QUIT_REQUEST, 0);
            } else {
                const char* cmdStr = "";
                switch (cli_gf_op) {
                case QSH_GEOFENCE_ADD:    cmdStr = "add";    break;
                case QSH_GEOFENCE_REMOVE: cmdStr = "remove"; break;
                case QSH_GEOFENCE_PAUSE:  cmdStr = "pause";  break;
                case QSH_GEOFENCE_RESUME: cmdStr = "resume"; break;
                default: break;
                }
                ret = executeGfCommand(cmdStr, cli_indices);
                if (0 == ret && QSH_GEOFENCE_REMOVE != cli_gf_op) {
                    stayResidentUntilStopped();
                }
                test_gf_start(QUIT_REQUEST, 0);
            }
        }

cli_done:
        exit_loop = 1;

    } else if (argc == 2) {
        /* ------------------------------------------------------------------ */
        /* FILE-BASED BATCH MODE                                               */
        /* ------------------------------------------------------------------ */
        /* Wait up to 5 s for the geofence service to become available */
        if (!waitForServiceAvailable(5)) {
            printf("File-batch: geofence service not available after 5s\n");
            ret = -1;
        } else {
            ret = loadReqFromFile(std::string(argv[1]));
        }
        exit_loop = 1;

    } else {
        /* ------------------------------------------------------------------ */
        /* INTERACTIVE MENU MODE                                               */
        /* ------------------------------------------------------------------ */
        while (0 == exit_loop) {
            printMenu();

            fflush(stdout);
            p = fgets(buf, 16, stdin);
            if (NULL == p) {
                printf("Error: fgets returned nullptr !!\n");
                continue;
            }

            if (p[0] == 'q') {
                test_gf_start(QUIT_REQUEST, 0);
                exit_loop = 1;
            }

            if (geoServiceStatus == SERVICE_AVAILABLE) {
                switch (p[0]) {
                case '1':
                    printGeofences(GEOFENCE_ALL);
                    break;
                case '2':
                    printGeofences(GEOFENCE_INACTIVE);
                    break;
                case '3':
                    printGeofences(GEOFENCE_ACTIVE | GEOFENCE_PAUSED);
                    break;
                case '4':
                    newCount = getGfEntries(QSH_GEOFENCE_ADD);
                    ret = test_gf_start(QSH_GEOFENCE_ADD, newCount);
                    if (0 == ret) {
                        printf("success\n");
                    } else {
                        printf("failed\n");
                        exit_loop = 1;
                    }
                    break;
                case '5':
                    newCount = getGfEntries(QSH_GEOFENCE_REMOVE);
                    ret = test_gf_start(QSH_GEOFENCE_REMOVE, newCount);
                    if (0 == ret) {
                        printf("success\n");
                    } else {
                        printf("failed\n");
                        exit_loop = 1;
                    }
                    break;
                case '6':
                    newCount = getGfEntries(QSH_GEOFENCE_MODIFY);
                    ret = test_gf_start(QSH_GEOFENCE_MODIFY, newCount);
                    if (0 == ret) {
                        printf("success\n");
                    } else {
                        printf("failed\n");
                        exit_loop = 1;
                    }
                    break;
                case '7':
                    newCount = getGfEntries(QSH_GEOFENCE_PAUSE);
                    ret = test_gf_start(QSH_GEOFENCE_PAUSE, newCount);
                    if (0 == ret) {
                        printf("success\n");
                    } else {
                        printf("failed\n");
                        exit_loop = 1;
                    }
                    break;
                case '8':
                    newCount = getGfEntries(QSH_GEOFENCE_RESUME);
                    ret = test_gf_start(QSH_GEOFENCE_RESUME, newCount);
                    if (0 == ret) {
                        printf("success\n");
                    } else {
                        printf("failed\n");
                        exit_loop = 1;
                    }
                    break;
                default:
                    break;
                }
            }
        }
    }

    if (myIsession){
        myIsession->close();
        myIsession.reset();
    }

    closeBreachLog();

    LOC_LOGd("Sensors Geofence Test completed - Exiting");
    return ret;
}
