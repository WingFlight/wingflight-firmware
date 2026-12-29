/*
 * This file is part of Rotorflight.
 *
 * Rotorflight is free software. You can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Rotorflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software. If not, see <https://www.gnu.org/licenses/>.
 */

#include "types.h"
#include "platform.h"

#include "pg/pg_ids.h"
#include "pg/gps_nav.h"

#include "flight/gps_nav.h"


PG_REGISTER_WITH_RESET_TEMPLATE(gpsNavConfig_t, gpsNavConfig, PG_GPS_NAV, 2);

PG_RESET_TEMPLATE(gpsNavConfig_t, gpsNavConfig,
    // Held at the 25 deg bank limit up to about 15 m/s; a faster model flies the tightest circle
    // the bank limit allows instead (about 87 m at 20 m/s), see updateGpsNav().
    .loiterRadiusM = 50,
    .loiterDirection = NAV_LOITER_CW,
    .rthAltitudeM = 50,
    .minSats = 6,
    .maxBankAngleDeg = 25,
    .maxPitchAngleDeg = 15,
    .bearingKp = 120,   // 1.2 deg bank per deg bearing error
    .altitudeKp = 100,  // 1.0 deg pitch per meter altitude error
    .altitudeKd = 200,  // 2.0 deg pitch per m/s climb rate
    .throttle = 65,
    .turnCoordination = 100,
);
