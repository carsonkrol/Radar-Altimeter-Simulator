// Radar Altimeter Simulator — SWA2114 KMDW->KTPA
//
// I used real ADS-B data from FlightAware for aircraft altitude and
// queried Open Topo Data's SRTM90m dataset for terrain elevation at
// each coordinate. The terrain values were fetched with Python
// and pasted in below
//
// This is modeled loosely on the Honeywell KRA-405B. A few things worth noting:
//
//   - The KRA-405B measures 0 to 2000 ft AGL
//
//   - It has three configurable trip points that trigger discrete outputs
//     when the aircraft descends below them. Factory defaults are
//     200 ft, 500 ft, and 1200 ft
//
//   - The real unit uses FMCW (frequency-modulated continuous wave),
//     not a simple ping-and-wait pulse. The round-trip time math here
//     shows the same underlying physics but isn't how the hardware
//     actually works internally
//
// Sources:
//   Fieldtech Avionics KRA-405B product page
//   Open Topo Data SRTM90m — opentopodata.org
//   FlightAware ADS-B tracklog for SWA2114

#include <iostream>
#include <iomanip>
#include <cmath>
#include <string>

const double SPEED_OF_LIGHT  = 299792458.0;  // in m/s
const double FEET_TO_METERS     = 0.3048;

// KRA-405B factory trip points in feet
const double TRIP_POINT_1_FT   = 200.0;
const double TRIP_POINT_2_FT   = 500.0;
const double TRIP_POINT_3_FT   = 1200.0;
const double MAX_RANGE_FT      = 2000.0;

struct Flight {
    const char* timestamp;
    double aircraft_altitude_ft;   // MSL, from FlightAware ADS-B
    double terrain_elevation_ft;   // MSL, from SRTM90m via opentopodata.org
};

// aircraft altitude: FlightAware ADS-B tracklog
// terrain elevation: SRTM90m fetched with Python
// open water returns null from the API — shown as 0 ft (Gulf of Mexico)
Flight flight_data[] = {
    // departure from KMDW
    { "20:35:47",    875,  607 },
    { "20:36:03",   1500,  604 },
    { "20:36:19",   1850,  604 },
    { "20:36:35",   2425,  610 },
    { "20:36:51",   3275,  610 },
    { "20:37:07",   4000,  614 },
    { "20:37:23",   4450,  636 },
    { "20:37:39",   4475,  676 },
    { "20:37:55",   4500,  656 },
    { "20:38:18",   4500,  617 },
    { "20:38:42",   4725,  600 },
    { "20:39:12",   5800,  663 },
    { "20:39:42",   7175,  705 },
    { "20:40:12",   9025,  692 },
    { "20:40:57",  11475,  741 },
    { "20:41:27",  12375,  794 },
    { "20:41:47",  14075,  728 },
    { "20:42:06",  15275,  686 },
    { "20:42:49",  16925,  715 },
    { "20:43:19",  18225,  666 },
    // cruise omitted — 38,000 to 41,000 ft, altimeter would be inactive
    // descent into KTPA
    { "22:14:16",  41000,    0 },
    { "22:15:16",  40950,    0 },
    { "22:15:46",  40450,    0 },
    { "22:16:10",  40100,    0 },
    { "22:16:36",  39600,    0 },
    { "22:17:12",  38225,    0 },
    { "22:17:42",  36875,    0 },
    { "22:18:12",  35500,    0 },
    { "22:18:42",  34000,    0 },
    { "22:19:12",  32375,    0 },
    { "22:19:42",  31250,    0 },
    { "22:20:12",  30025,    0 },
    { "22:20:42",  28900,    0 },
    { "22:21:12",  27675,    0 },
    { "22:21:42",  27000,    0 },
    { "22:22:12",  26575,    0 },
    { "22:22:43",  25700,    0 },
    { "22:23:13",  24575,    0 },
    { "22:23:43",  23200,    0 },
    { "22:24:14",  21925,    0 },
    { "22:24:44",  21000,    0 },
    { "22:25:14",  20025,    0 },
    { "22:25:44",  19050,    0 },
    { "22:26:14",  18150,    0 },
    { "22:26:44",  17025,    0 },
    { "22:27:14",  15900,    0 },
    { "22:27:44",  14950,    0 },
    { "22:28:14",  13950,    0 },
    { "22:28:44",  12975,    0 },
    { "22:29:14",  11925,    0 },
    { "22:29:44",  10875,    0 },
    { "22:30:14",  10775,    0 },
    { "22:30:45",  10775,    0 },
    { "22:31:16",  10775,    0 },
    { "22:31:44",  10775,    0 },
    { "22:32:26",  10300,    0 },
    { "22:32:47",   9975,    0 },
    { "22:33:17",   9750,   13 },
    { "22:33:47",   9100,   13 },
    { "22:34:17",   8425,   16 },
    { "22:34:47",   7725,   13 },
    { "22:35:17",   7025,   30 },
    { "22:35:47",   6350,   30 },
    { "22:36:05",   5950,   13 },
    { "22:36:22",   5525,   13 },
    { "22:36:46",   4925,    0 },
    { "22:36:59",   4600,    0 },
    { "22:37:02",   4500,    0 },
    { "22:37:18",   4125,    0 },
    { "22:37:34",   3775,    0 },
    { "22:37:50",   3425,    0 },
    { "22:38:06",   3175,   26 },
    { "22:38:22",   3000,   26 },
    { "22:38:38",   2900,    3 },
    { "22:38:54",   2775,    0 },
    { "22:39:10",   2325,    0 },
    { "22:39:26",   1825,    0 },
    { "22:39:42",   1525,   10 },
    { "22:39:58",   1475,    0 },
    { "22:40:14",   1275,    0 },
    { "22:40:30",   1050,    0 },
    { "22:40:46",    850,    0 },
    { "22:41:02",    650,    0 },
    { "22:41:18",    450,    0 },
    { "22:41:34",    250,   10 },
    { "22:41:50",     50,   20 },
    { "22:42:06",     13,   13 },
    { "22:42:22",     13,   13 }
};

double height_above_ground(const Flight& s) {
    return s.aircraft_altitude_ft - s.terrain_elevation_ft;
}

// see note at top about FMCW — this is simplified round-trip time math
double round_trip_pulse_microseconds(double altitude_above_ground_ft) {
    double altitude_meters = altitude_above_ground_ft * FEET_TO_METERS;
    return (2.0 * altitude_meters / SPEED_OF_LIGHT) * 1e6;
}

std::string trip_status(double altitude_above_ground_ft) {
    if (altitude_above_ground_ft > MAX_RANGE_FT) return "      Out of Range";
    if (altitude_above_ground_ft <= 0)           return "      GROUND";
    if (altitude_above_ground_ft <= TRIP_POINT_1_FT) return "!!! TRIP 1 <= 200 ft";
    if (altitude_above_ground_ft <= TRIP_POINT_2_FT) return " ⚠  TRIP 2 <= 500 ft";
    if (altitude_above_ground_ft <= TRIP_POINT_3_FT) return "    TRIP 3 <= 1200 ft";
    return                                            "    ok";
}

void print_clearance_bar(double altitude_above_ground_ft, int bar_width = 30) {
    if (altitude_above_ground_ft > MAX_RANGE_FT || altitude_above_ground_ft == 0) {
        std::cout << std::string(bar_width + 2, ' ');
        return;
    }
    
    double clamped = std::min(std::max(altitude_above_ground_ft, 0.0), MAX_RANGE_FT);
    int filled_cells = static_cast<int>((clamped / MAX_RANGE_FT) * bar_width);

    char fill_character = '=';
    if      (altitude_above_ground_ft <= TRIP_POINT_1_FT) fill_character = '!';
    else if (altitude_above_ground_ft <= TRIP_POINT_2_FT) fill_character = '-';

    std::cout << "[";
    
    for (int cell = 0; cell < bar_width; cell++)
        std::cout << (cell < filled_cells ? fill_character : ' ');
        
    std::cout << "]";
}

int main() {
    int num_rows = sizeof(flight_data) / sizeof(flight_data[0]);

    std::cout << "\n  SWA2114 KMDW -> KTPA — Radar Altimeter Simulator\n";
    std::cout << "  Aircraft altitude: FlightAware ADS-B\n";
    std::cout << "  Terrain altitude: SRTM90m via opentopodata.org\n";
    std::cout << "  KRA-405B trip points: 200ft / 500ft / 1200ft  |  max range: 2000ft AGL\n\n";

    std::cout << std::right
              << std::setw(10) << "Time"
              << std::setw(14) << " Aircraft(ft)"
              << std::setw(12) << " Terrain(ft)"
              << std::setw(9)  << " AGL(ft)"
              << std::setw(21) << " Pulse(microseconds)"
              << "  Bar                               Status\n";
    std::cout << "  " << std::string(120, '-') << "\n";

    double lowest_agl_ft = 1e9;
    std::string lowest_agl_time;
    int trip_1_count = 0;
    int trip_2_count = 0;
    int trip_3_count = 0;
    int out_of_range_count = 0;

    for (int i = 0; i < num_rows; i++) {
        double agl_ft = height_above_ground(flight_data[i]);
        bool altimeter_active = agl_ft > 0 && agl_ft <= MAX_RANGE_FT;
        double pulse_time_microseconds = altimeter_active ? round_trip_pulse_microseconds(agl_ft) : 0.0;

        if (altimeter_active && agl_ft < lowest_agl_ft) {
            lowest_agl_ft = agl_ft;
            lowest_agl_time = flight_data[i].timestamp;
        }

        if (agl_ft > MAX_RANGE_FT) out_of_range_count++;
        else if (agl_ft <= TRIP_POINT_1_FT && agl_ft > 0) trip_1_count++;
        else if (agl_ft <= TRIP_POINT_2_FT && agl_ft > 0) trip_2_count++;
        else if (agl_ft <= TRIP_POINT_3_FT && agl_ft > 0) trip_3_count++;

        std::cout << std::fixed
                  << std::setw(10) << flight_data[i].timestamp
                  << std::setw(14) << std::setprecision(0) << flight_data[i].aircraft_altitude_ft
                  << std::setw(12) << flight_data[i].terrain_elevation_ft
                  << std::setw(9)  << agl_ft;

        if (altimeter_active)
            std::cout << std::setw(21) << std::setprecision(4) << pulse_time_microseconds;
        else
            std::cout << std::setw(21) << "—";

        std::cout << "  ";
        print_clearance_bar(agl_ft);
        std::cout << " " << trip_status(agl_ft) << "\n";
    }

    std::cout << "  " << std::string(120, '-') << "\n\n";
    std::cout << "  Results\n";
    std::cout << "  " << std::string(50, '-') << "\n";
    std::cout << std::fixed << std::setprecision(0);

    if (lowest_agl_ft < 1e9)
        std::cout << "  Lowest AGL in range: " << lowest_agl_ft
                  << " ft (t = " << lowest_agl_time << ")\n";

    std::cout << "  Trip 1 (<= 200 ft)      :  " << trip_1_count     << " rows\n";
    std::cout << "  Trip 2 (<= 500ft)       :  " << trip_2_count     << " rows\n";
    std::cout << "  Trip 3 (<= 1200 ft)     :  " << trip_3_count     << " rows\n";
    std::cout << "  Out of Range (> 2000 ft): " << out_of_range_count << " rows\n\n";
    std::cout << "  Terrain: SRTM90m via opentopodata.org\n";
    std::cout << "  null elevation (open water) -> 0 ft terrain\n\n";

    return 0;
}
