/* SPDX-License-Identifier: GPL-3.0 */

/*
 * Geozone floating-point oracle.
 *
 * Test-only.  This file and geozone_float_ref.c must never be linked into
 * firmware: they carry the official iNav 8.0.0 formulas in IEEE-754 binary64
 * so the integer flight implementation can be compared against a reference
 * that never saturates.  Generic conversions live in float_ref.h.
 *
 * Stub created by task B1; the formula declarations land with tasks G3/G4.
 */
#pragma once
