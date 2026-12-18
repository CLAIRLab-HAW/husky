// SPDX-License-Identifier: LGPL-2.1-or-later
/*
 * This file is part of Cockpit ROS 2 Diagnostics.
 *
 * Copyright (C) 2025 Clearpath Robotics, Inc., a Rockwell Automation Company. All rights reserved.
 *
 * Cockpit ROS 2 Diagnostics is free software; you can redistribute it and/or modify it
 * under the terms of the GNU Lesser General Public License as published by
 * the Free Software Foundation; either version 2.1 of the License, or
 * (at your option) any later version.
 *
 * Cockpit ROS 2 Diagnostics is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public License
 * along with Cockpit; If not, see <http://www.gnu.org/licenses/>.
 */

export interface DiagnosticsEntry {
    name: string;
    path: string;
    rawName: string;
    message: string;
    // Level this entry is *displayed* at. Equal to reported_level unless a
    // severity override applied (see utils/severity.ts).
    severity_level: number;
    // Level as published by ROS, kept so the detail drawer can show both.
    reported_level: number;
    // Why the displayed level deviates; null when it does not.
    override_reason: string | null;
    hardware_id: string | null;
    // eslint-disable-next-line @typescript-eslint/no-explicit-any
    values: { [key: string]: any } | null;
    children: DiagnosticsEntry[];
}

export interface DiagnosticsStatus {
    timestamp: number;
    /* When this page received it [ms, performance.now()]: monotonic, unlike the robot's stamp or the wall clock. */
    receivedAt: number;
    level: number;
    diagnostics: DiagnosticsEntry[];
}

export interface DiagnosticStatusMessage {
    name: string;
    message: string;
    level?: number;
    hardware_id: string;
    values?: { key: string; value: string }[] | Record<string, string>;
}

export interface DiagnosticArrayMessage {
    status: DiagnosticStatusMessage[];
    header?: { stamp?: { sec: number; nanosec: number } };
}
