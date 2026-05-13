/*
 Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 SPDX-License-Identifier: BSD-3-Clause-Clear
*/

// =============================================================================
// LcaLiaVtsTestSuite.h
// Android VTS-Equivalent GNSS Test Suite at LCA/LIA Native Layer
// Reference: hardware/interfaces/gnss/aidl/vts
// =============================================================================
#pragma once

#include <string>
#include <vector>

/**
 * Entry point – mirrors runLcaLiaTestSuite() convention
 * @param argc Number of filter arguments
 * @param argv Array of filter strings (TC-ID prefixes)
 * @return 0 on all pass, non-zero on failure
 */
int runLcaLiaVtsTestSuite(int argc, char** argv);

/** Print the TC-ID/API catalog used by help and filtering. */
void printVtsCatalog();
