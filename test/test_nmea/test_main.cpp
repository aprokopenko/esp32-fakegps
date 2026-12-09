// Host tests for the NMEA 0183 encoder.
#include <unity.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "gps_time.h"
#include "nmea.h"
#include "sky.h"

void setUp() {}
void tearDown() {}

// ---- Helpers ----------------------------------------------------------------

// Collect all sentences that the encoder sends to the sink.
typedef std::vector<std::string> Lines;

static void collect_sink(const char *line, size_t len, void *ctx) {
  static_cast<Lines *>(ctx)->push_back(std::string(line, len));
}

static int count_char(const std::string &s, char c) {
  int n = 0;
  for (char x : s) n += (x == c) ? 1 : 0;
  return n;
}

// Split the text between '$' and '*' at the commas.
static std::vector<std::string> fields(const std::string &line) {
  const size_t star = line.find('*');
  const std::string body = line.substr(1, star - 1);
  std::vector<std::string> out;
  size_t start = 0;
  for (;;) {
    const size_t c = body.find(',', start);
    if (c == std::string::npos) {
      out.push_back(body.substr(start));
      break;
    }
    out.push_back(body.substr(start, c - start));
    start = c + 1;
  }
  return out;
}

// Fix at Kyiv, UTC 2025-12-09 11:33:20.000, 9 used satellites, standing still.
static ReceiverState make_fix_state() {
  ReceiverState s;
  s.output_enabled = true;
  s.time_valid = true;
  s.utc_ms = 1765280000000LL;
  s.fix = FixType::Fix3D;
  s.lat = 50.4501;
  s.lon = 30.5234;
  s.alt_msl_m = 180.0f;
  s.geoid_sep_m = 25.0f;
  s.speed_mps = 0.0f;
  s.course_deg = 0.0f;
  s.hdop = 0.8f;
  s.vdop = 1.1f;
  s.pdop = 1.4f;
  s.num_used = 9;
  return s;
}

static ReceiverState make_nofix_state() {
  ReceiverState s;
  s.output_enabled = true;
  s.time_valid = true;
  s.utc_ms = 1765280000000LL;
  return s;
}

// Fix state with a realistic sky.
static ReceiverState make_sky_state(uint32_t seed) {
  ReceiverState s = make_fix_state();
  Sky sky(seed);
  SignalConditions c;
  s.num_used = sky.update(100.0, c, s);
  return s;
}

static std::string one(size_t (*fn)(const ReceiverState &, const nmea::Options &, char *, size_t),
                       const ReceiverState &s, const nmea::Options &o) {
  char buf[nmea::kMaxSentence];
  const size_t n = fn(s, o, buf, sizeof buf);
  TEST_ASSERT_TRUE_MESSAGE(n > 0, "builder returned 0");
  TEST_ASSERT_EQUAL_UINT_MESSAGE(strlen(buf), n, "returned length must match the string length");
  return std::string(buf, n);
}

// ---- Checksum -----------------------------------------------------------------

void test_checksum_known() {
  TEST_ASSERT_EQUAL_HEX8(0x5B, nmea::checksum("$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,*5B"));
}

void test_checksum_without_dollar_and_star() {
  TEST_ASSERT_EQUAL_HEX8(nmea::checksum("$AB"), nmea::checksum("AB*FF"));
  TEST_ASSERT_EQUAL_HEX8('A' ^ 'B', nmea::checksum("$AB*00"));
  TEST_ASSERT_EQUAL_HEX8(0, nmea::checksum("$"));
}

// ---- Exact sentences ------------------------------------------------------------

void test_gga_exact() {
  const ReceiverState s = make_fix_state();
  nmea::Options o;
  // Checksum 0x48 computed with a small Python script.
  TEST_ASSERT_EQUAL_STRING("$GNGGA,113320.00,5027.00600,N,03031.40400,E,1,09,0.80,180.0,M,25.0,M,,*48\r\n",
                           one(nmea::build_gga, s, o).c_str());
}

void test_rmc_exact() {
  const ReceiverState s = make_fix_state();
  nmea::Options o;
  TEST_ASSERT_EQUAL_STRING("$GNRMC,113320.00,A,5027.00600,N,03031.40400,E,0.000,0.00,091225,,,A,V*02\r\n",
                           one(nmea::build_rmc, s, o).c_str());
}

void test_vtg_exact() {
  const ReceiverState s = make_fix_state();
  nmea::Options o;
  TEST_ASSERT_EQUAL_STRING("$GNVTG,0.00,T,,M,0.000,N,0.000,K,A*23\r\n", one(nmea::build_vtg, s, o).c_str());
}

void test_gll_exact() {
  const ReceiverState s = make_fix_state();
  nmea::Options o;
  TEST_ASSERT_EQUAL_STRING("$GNGLL,5027.00600,N,03031.40400,E,113320.00,A,A*72\r\n",
                           one(nmea::build_gll, s, o).c_str());
}

void test_moving_values() {
  ReceiverState s = make_fix_state();
  s.speed_mps = 10.0f;
  s.course_deg = 123.45f;
  nmea::Options o;
  const std::string rmc = one(nmea::build_rmc, s, o);
  // 10 m/s = 19.438 knots.
  TEST_ASSERT_NOT_NULL_MESSAGE(strstr(rmc.c_str(), ",19.438,123.45,091225,"), "RMC speed and course");
  const std::string vtg = one(nmea::build_vtg, s, o);
  TEST_ASSERT_NOT_NULL_MESSAGE(strstr(vtg.c_str(), "$GNVTG,123.45,T,,M,19.438,N,36.000,K,A*"), "VTG speed and course");
}

// ---- Coordinates ------------------------------------------------------------------

void test_coord_rounding_up() {
  ReceiverState s = make_fix_state();
  s.lat = 50.9999999999;
  nmea::Options o;
  const std::string gga = one(nmea::build_gga, s, o);
  TEST_ASSERT_NOT_NULL_MESSAGE(strstr(gga.c_str(), ",5100.00000,N,"), "50.9999999999 must print 5100.00000,N");
  TEST_ASSERT_NULL_MESSAGE(strstr(gga.c_str(), "5060."), "minutes must never print as 60");
}

void test_coord_rounding_lon() {
  ReceiverState s = make_fix_state();
  s.lon = 29.9999999999;
  nmea::Options o;
  const std::string gga = one(nmea::build_gga, s, o);
  TEST_ASSERT_NOT_NULL_MESSAGE(strstr(gga.c_str(), ",03000.00000,E,"), "29.9999999999 must print 03000.00000,E");
}

void test_coord_south_west() {
  ReceiverState s = make_fix_state();
  s.lat = -33.5;
  s.lon = -70.25;
  nmea::Options o;
  const std::string gga = one(nmea::build_gga, s, o);
  TEST_ASSERT_NOT_NULL_MESSAGE(strstr(gga.c_str(), ",3330.00000,S,07015.00000,W,"), "negative lat/lon give S and W");
}

void test_coord_lon_zero_padding() {
  ReceiverState s = make_fix_state();
  s.lon = 5.5;
  nmea::Options o;
  std::string gga = one(nmea::build_gga, s, o);
  TEST_ASSERT_NOT_NULL_MESSAGE(strstr(gga.c_str(), ",00530.00000,E,"), "lon 5.5 must be 00530.00000 (3 digits)");
  s.lon = 120.5;
  gga = one(nmea::build_gga, s, o);
  TEST_ASSERT_NOT_NULL_MESSAGE(strstr(gga.c_str(), ",12030.00000,E,"), "lon 120.5 must be 12030.00000");
  s.lon = 0.0;
  gga = one(nmea::build_gga, s, o);
  TEST_ASSERT_NOT_NULL_MESSAGE(strstr(gga.c_str(), ",00000.00000,E,"), "lon 0 must be 00000.00000");
}

void test_coord_lat_zero_padding() {
  ReceiverState s = make_fix_state();
  s.lat = 3.25;
  nmea::Options o;
  const std::string gga = one(nmea::build_gga, s, o);
  TEST_ASSERT_NOT_NULL_MESSAGE(strstr(gga.c_str(), ",0315.00000,N,"), "lat 3.25 must be 0315.00000 (2 digits)");
}

// ---- No fix and time ----------------------------------------------------------------

void test_no_fix_gga() {
  const ReceiverState s = make_nofix_state();
  nmea::Options o;
  // Checksum 0x7A computed with a small Python script.
  TEST_ASSERT_EQUAL_STRING("$GNGGA,113320.00,,,,,0,00,99.99,,,,,,*7A\r\n", one(nmea::build_gga, s, o).c_str());
}

void test_no_fix_rmc() {
  const ReceiverState s = make_nofix_state();
  nmea::Options o;
  const std::string rmc = one(nmea::build_rmc, s, o);
  TEST_ASSERT_EQUAL_STRING("$GNRMC,113320.00,V,,,,,,,091225,,,N,V*16\r\n", rmc.c_str());
  const std::vector<std::string> f = fields(rmc);
  TEST_ASSERT_EQUAL_STRING_MESSAGE("V", f[2].c_str(), "RMC status must be V");
  TEST_ASSERT_EQUAL_STRING_MESSAGE("N", f[12].c_str(), "RMC posMode must be N");
}

void test_no_fix_vtg_gll() {
  const ReceiverState s = make_nofix_state();
  nmea::Options o;
  TEST_ASSERT_EQUAL_STRING("$GNVTG,,,,,,,,,N*2E\r\n", one(nmea::build_vtg, s, o).c_str());
  const std::vector<std::string> f = fields(one(nmea::build_gll, s, o));
  TEST_ASSERT_EQUAL_STRING_MESSAGE("V", f[6].c_str(), "GLL status must be V");
  TEST_ASSERT_EQUAL_STRING_MESSAGE("N", f[7].c_str(), "GLL posMode must be N");
}

void test_time_invalid_gives_empty_fields() {
  ReceiverState s = make_fix_state();
  s.time_valid = false;
  nmea::Options o;
  std::vector<std::string> f = fields(one(nmea::build_gga, s, o));
  TEST_ASSERT_EQUAL_STRING_MESSAGE("", f[1].c_str(), "GGA time must be empty");
  f = fields(one(nmea::build_rmc, s, o));
  TEST_ASSERT_EQUAL_STRING_MESSAGE("", f[1].c_str(), "RMC time must be empty");
  TEST_ASSERT_EQUAL_STRING_MESSAGE("", f[9].c_str(), "RMC date must be empty");
  f = fields(one(nmea::build_gll, s, o));
  TEST_ASSERT_EQUAL_STRING_MESSAGE("", f[5].c_str(), "GLL time must be empty");
}

void test_millisecond_truncated_to_centiseconds() {
  ReceiverState s = make_fix_state();
  s.utc_ms += 450;
  nmea::Options o;
  const std::vector<std::string> f = fields(one(nmea::build_gga, s, o));
  TEST_ASSERT_EQUAL_STRING("113320.45", f[1].c_str());
}

void test_talker_gp() {
  ReceiverState s = make_sky_state(42);
  nmea::Options o;
  o.talker_gp = true;
  Lines lines;
  nmea::build_epoch(s, o, 0, collect_sink, &lines);
  TEST_ASSERT_TRUE_MESSAGE(lines.size() >= 6, "expect at least one sentence per type");
  for (const std::string &l : lines) {
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, l.compare(0, 3, "$GP"), l.c_str());
  }
  o.talker_gp = false;
  lines.clear();
  nmea::build_epoch(s, o, 0, collect_sink, &lines);
  bool saw_gn = false;
  for (const std::string &l : lines) saw_gn = saw_gn || l.compare(0, 3, "$GN") == 0;
  TEST_ASSERT_TRUE_MESSAGE(saw_gn, "default talker is GN");
}

// ---- Whole epoch rules ----------------------------------------------------------------

static void check_epoch_sentences(const ReceiverState &s, const nmea::Options &o) {
  Lines lines;
  nmea::build_epoch(s, o, 0, collect_sink, &lines);
  TEST_ASSERT_TRUE_MESSAGE(!lines.empty(), "epoch must produce sentences");
  for (const std::string &l : lines) {
    const char *msg = l.c_str();
    TEST_ASSERT_EQUAL_INT_MESSAGE('$', l[0], msg);
    TEST_ASSERT_TRUE_MESSAGE(l.size() <= 84, msg);
    TEST_ASSERT_TRUE_MESSAGE(l.size() >= 2 && l.compare(l.size() - 2, 2, "\r\n") == 0, msg);
    TEST_ASSERT_EQUAL_INT_MESSAGE(1, count_char(l, '*'), msg);
    const size_t star = l.find('*');
    TEST_ASSERT_EQUAL_UINT_MESSAGE(l.size() - 5, star, msg);  // "*hh\r\n"
    const unsigned got = static_cast<unsigned>(strtoul(l.substr(star + 1, 2).c_str(), nullptr, 16));
    TEST_ASSERT_EQUAL_HEX8_MESSAGE(nmea::checksum(l.c_str()), got, msg);
    TEST_ASSERT_EQUAL_INT_MESSAGE(1, count_char(l, '\n'), msg);

    const std::string type = l.substr(3, 3);
    const int commas = count_char(l, ',');
    if (type == "GGA") TEST_ASSERT_EQUAL_INT_MESSAGE(14, commas, msg);
    else if (type == "RMC") TEST_ASSERT_EQUAL_INT_MESSAGE(13, commas, msg);
    else if (type == "VTG") TEST_ASSERT_EQUAL_INT_MESSAGE(9, commas, msg);
    else if (type == "GSA") TEST_ASSERT_EQUAL_INT_MESSAGE(18, commas, msg);
    else if (type == "GLL") TEST_ASSERT_EQUAL_INT_MESSAGE(7, commas, msg);
    else TEST_ASSERT_TRUE_MESSAGE(type == "GSV", msg);
  }
}

void test_epoch_sentences_fix() {
  nmea::Options o;
  check_epoch_sentences(make_sky_state(42), o);
  o.talker_gp = true;
  check_epoch_sentences(make_sky_state(42), o);
}

void test_epoch_sentences_no_fix() {
  nmea::Options o;
  check_epoch_sentences(make_nofix_state(), o);
  ReceiverState s = make_sky_state(7);
  s.fix = FixType::None;
  s.num_used = 0;
  check_epoch_sentences(s, o);
}

void test_epoch_sentences_2d() {
  ReceiverState s = make_sky_state(9);
  s.fix = FixType::Fix2D;
  nmea::Options o;
  check_epoch_sentences(s, o);
  Lines lines;
  nmea::build_gsa(s, o, collect_sink, &lines);
  TEST_ASSERT_TRUE_MESSAGE(!lines.empty(), "GSA expected");
  TEST_ASSERT_EQUAL_STRING_MESSAGE("2", fields(lines[0])[2].c_str(), "GSA navMode is 2 for a 2D fix");
}

void test_epoch_order() {
  nmea::Options o;
  Lines lines;
  nmea::build_epoch(make_sky_state(42), o, 0, collect_sink, &lines);
  // u-blox order: RMC, VTG, GGA, GSA, GSV, GLL.
  TEST_ASSERT_TRUE(lines.size() >= 6);
  TEST_ASSERT_EQUAL_STRING("RMC", lines.front().substr(3, 3).c_str());
  TEST_ASSERT_EQUAL_STRING("VTG", lines[1].substr(3, 3).c_str());
  TEST_ASSERT_EQUAL_STRING("GGA", lines[2].substr(3, 3).c_str());
  TEST_ASSERT_EQUAL_STRING("GLL", lines.back().substr(3, 3).c_str());
}

void test_gsa_lists_used_sats_only() {
  ReceiverState s = make_sky_state(42);
  nmea::Options o;
  Lines lines;
  nmea::build_gsa(s, o, collect_sink, &lines);
  int listed = 0;
  for (const std::string &l : lines) {
    const std::vector<std::string> f = fields(l);
    TEST_ASSERT_EQUAL_INT(18, static_cast<int>(f.size()) - 1);
    for (int i = 3; i <= 14; ++i) listed += f[i].empty() ? 0 : 1;
  }
  TEST_ASSERT_EQUAL_INT_MESSAGE(s.num_used, listed, "GSA must list exactly the used satellites");
}

// ---- GSV ------------------------------------------------------------------------------

static ReceiverState make_gps_sats(int n) {
  ReceiverState s = make_fix_state();
  s.num_sats = static_cast<uint8_t>(n);
  for (int i = 0; i < n; ++i) {
    SatInfo &t = s.sats[i];
    t.gnss = Gnss::Gps;
    t.svid = static_cast<uint8_t>(i + 1);
    t.elev_deg = static_cast<int8_t>(10 + i);
    t.azim_deg = static_cast<uint16_t>(20 * i);
    t.cno = static_cast<uint8_t>(30 + i);
    t.used = true;
  }
  return s;
}

void test_gsv_message_count() {
  const int counts[] = {0, 1, 3, 4, 5, 8, 9, 12};
  for (int n : counts) {
    const ReceiverState s = make_gps_sats(n);
    nmea::Options o;
    Lines lines;
    nmea::build_gsv(s, o, collect_sink, &lines);
    const int expected_msgs = n == 0 ? 1 : (n + 3) / 4;
    char msg[80];
    snprintf(msg, sizeof msg, "GSV message count for %d sats", n);
    TEST_ASSERT_EQUAL_INT_MESSAGE(expected_msgs, static_cast<int>(lines.size()), msg);
    for (size_t k = 0; k < lines.size(); ++k) {
      const std::vector<std::string> f = fields(lines[k]);
      TEST_ASSERT_EQUAL_STRING_MESSAGE("GPGSV", f[0].c_str(), "GPS GSV talker");
      TEST_ASSERT_EQUAL_INT_MESSAGE(expected_msgs, atoi(f[1].c_str()), "field 1 = total messages");
      TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(k) + 1, atoi(f[2].c_str()), "field 2 = message number");
      TEST_ASSERT_EQUAL_INT_MESSAGE(n, atoi(f[3].c_str()), "field 3 = total satellites");
      TEST_ASSERT_TRUE_MESSAGE(lines[k].size() <= 84, "GSV length");
    }
  }
}

void test_gsv_sat_fields() {
  const ReceiverState s = make_gps_sats(5);
  nmea::Options o;
  Lines lines;
  nmea::build_gsv(s, o, collect_sink, &lines);
  TEST_ASSERT_EQUAL_INT(2, static_cast<int>(lines.size()));
  // First sat: svid 1, elevation 10, azimuth 0, C/N0 30. Signal id 1 at the end.
  TEST_ASSERT_EQUAL_STRING("$GPGSV,2,1,05,01,10,000,30,02,11,020,31,03,12,040,32,04,13,060,33,1*",
                           lines[0].substr(0, lines[0].find('*') + 1).c_str());
  // The second message has one satellite.
  TEST_ASSERT_EQUAL_STRING("$GPGSV,2,2,05,05,14,080,34,1*", lines[1].substr(0, lines[1].find('*') + 1).c_str());
}

void test_gsv_untracked_sat_has_empty_cno() {
  ReceiverState s = make_gps_sats(1);
  s.sats[0].cno = 0;
  s.sats[0].used = false;
  nmea::Options o;
  Lines lines;
  nmea::build_gsv(s, o, collect_sink, &lines);
  TEST_ASSERT_EQUAL_INT(1, static_cast<int>(lines.size()));
  TEST_ASSERT_EQUAL_STRING("$GPGSV,1,1,01,01,10,000,,1*", lines[0].substr(0, lines[0].find('*') + 1).c_str());
}

void test_gsv_per_system() {
  ReceiverState s = make_sky_state(42);
  nmea::Options o;
  Lines lines;
  nmea::build_gsv(s, o, collect_sink, &lines);
  const char *talkers[] = {"GP", "GL", "GA"};
  const Gnss systems[] = {Gnss::Gps, Gnss::Glonass, Gnss::Galileo};
  for (int g = 0; g < 3; ++g) {
    int count = 0;
    for (int i = 0; i < s.num_sats; ++i) count += s.sats[i].gnss == systems[g] ? 1 : 0;
    int msgs = 0;
    for (const std::string &l : lines) {
      if (l.compare(1, 2, talkers[g]) != 0) continue;
      const std::vector<std::string> f = fields(l);
      ++msgs;
      TEST_ASSERT_EQUAL_INT_MESSAGE(count, atoi(f[3].c_str()), "field 3 = satellites of the system");
    }
    const int expected = count == 0 ? (g == 0 ? 1 : 0) : (count + 3) / 4;
    char msg[80];
    snprintf(msg, sizeof msg, "GSV messages for talker %s with %d sats", talkers[g], count);
    TEST_ASSERT_EQUAL_INT_MESSAGE(expected, msgs, msg);
  }
}

// ---- Rates -----------------------------------------------------------------------------

static int count_type(const Lines &lines, const char *type) {
  int n = 0;
  for (const std::string &l : lines) n += l.compare(3, 3, type) == 0 ? 1 : 0;
  return n;
}

void test_rate_every_second_epoch() {
  const ReceiverState s = make_sky_state(42);
  nmea::Options o;
  o.rate[nmea::kGGA] = 2;
  for (uint32_t epoch = 0; epoch < 6; ++epoch) {
    Lines lines;
    nmea::build_epoch(s, o, epoch, collect_sink, &lines);
    const int want = (epoch % 2 == 0) ? 1 : 0;
    char msg[60];
    snprintf(msg, sizeof msg, "GGA count in epoch %u", static_cast<unsigned>(epoch));
    TEST_ASSERT_EQUAL_INT_MESSAGE(want, count_type(lines, "GGA"), msg);
    TEST_ASSERT_EQUAL_INT_MESSAGE(1, count_type(lines, "RMC"), "other messages keep rate 1");
  }
}

void test_rate_zero_is_off() {
  const ReceiverState s = make_sky_state(42);
  nmea::Options o;
  o.rate[nmea::kGGA] = 0;
  o.rate[nmea::kGSV] = 0;
  for (uint32_t epoch = 0; epoch < 4; ++epoch) {
    Lines lines;
    nmea::build_epoch(s, o, epoch, collect_sink, &lines);
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, count_type(lines, "GGA"), "GGA must never appear");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, count_type(lines, "GSV"), "GSV must never appear");
    TEST_ASSERT_EQUAL_INT_MESSAGE(1, count_type(lines, "VTG"), "VTG still on");
  }
}

void test_all_rates_zero_gives_nothing() {
  const ReceiverState s = make_sky_state(42);
  nmea::Options o;
  for (int i = 0; i < nmea::kMsgCount; ++i) o.rate[i] = 0;
  Lines lines;
  nmea::build_epoch(s, o, 0, collect_sink, &lines);
  TEST_ASSERT_EQUAL_INT(0, static_cast<int>(lines.size()));
}

void test_small_buffer_returns_zero() {
  const ReceiverState s = make_fix_state();
  nmea::Options o;
  char tiny[20];
  TEST_ASSERT_EQUAL_UINT_MESSAGE(0, nmea::build_gga(s, o, tiny, sizeof tiny), "too small buffer gives 0");
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_checksum_known);
  RUN_TEST(test_checksum_without_dollar_and_star);
  RUN_TEST(test_gga_exact);
  RUN_TEST(test_rmc_exact);
  RUN_TEST(test_vtg_exact);
  RUN_TEST(test_gll_exact);
  RUN_TEST(test_moving_values);
  RUN_TEST(test_coord_rounding_up);
  RUN_TEST(test_coord_rounding_lon);
  RUN_TEST(test_coord_south_west);
  RUN_TEST(test_coord_lon_zero_padding);
  RUN_TEST(test_coord_lat_zero_padding);
  RUN_TEST(test_no_fix_gga);
  RUN_TEST(test_no_fix_rmc);
  RUN_TEST(test_no_fix_vtg_gll);
  RUN_TEST(test_time_invalid_gives_empty_fields);
  RUN_TEST(test_millisecond_truncated_to_centiseconds);
  RUN_TEST(test_talker_gp);
  RUN_TEST(test_epoch_sentences_fix);
  RUN_TEST(test_epoch_sentences_no_fix);
  RUN_TEST(test_epoch_sentences_2d);
  RUN_TEST(test_epoch_order);
  RUN_TEST(test_gsa_lists_used_sats_only);
  RUN_TEST(test_gsv_message_count);
  RUN_TEST(test_gsv_sat_fields);
  RUN_TEST(test_gsv_untracked_sat_has_empty_cno);
  RUN_TEST(test_gsv_per_system);
  RUN_TEST(test_rate_every_second_epoch);
  RUN_TEST(test_rate_zero_is_off);
  RUN_TEST(test_all_rates_zero_gives_nothing);
  RUN_TEST(test_small_buffer_returns_zero);
  return UNITY_END();
}
