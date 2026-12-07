/*
 Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 SPDX-License-Identifier: BSD-3-Clause-Clear
*/

 /* LcaLiaTestSuite.h
 *
 * Public entry point for the L0 LCA/LIA test suite.
 * Call runLcaLiaTestSuite() to execute the full test suite (or a filtered
 * subset when TC-ID filter arguments are supplied).
 *
 * Usage from main.cpp:
 *   location_client_api_testapp -L              // run all LCA/LIA tests
 *   location_client_api_testapp -L LIA-003      // run only LIA-003 sub-tests
 *   location_client_api_testapp -L LCA-002 LIA-026  // selective run
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  Entry point for the L0 LCA/LIA automated test suite.
 *
 * @param argc  Number of TC-ID filter strings (0 = run all tests).
 * @param argv  Array of TC-ID filter strings, e.g. {"LIA-003", "LIA-026"}.
 *              Prefix matching is supported (e.g. "LIA-003" matches
 *              "LIA-003", "LIA-003-GPS", "LIA-003B-GALILEO", …).
 * @return 0 on success (suite executed), non-zero on fatal init failure.
 */
int runLcaLiaTestSuite(int argc, char** argv);

#ifdef __cplusplus
}
#endif

/** Print the TC-ID/API catalog used by help and filtering. */
void printLcaLiaCatalog();
