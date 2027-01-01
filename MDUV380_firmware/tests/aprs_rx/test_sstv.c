// Host test for the SSTV decoder: encode a test card in each mode, decode it back.
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "functions/sstvRx.h"

#define FS 8000.0
static int16_t *buf; static size_t nbuf, cap;
static double phase;
static unsigned rngState = 1;
static double rate = FS; // sender sample clock (skew test)
static double tAcc;      // fractional samples carried

static double noise(void) { double s = 0; for (int i = 0; i < 12; i++) { rngState = rngState * 1103515245u + 12345u; s += ((rngState >> 8) & 0xFFFF) / 65536.0; } return s - 6.0; }
static double noiseAmp;
static double dcOffset, humAmp, humPhase; // real radio audio: DC offset of the codec, 50 Hz mains hum
static void tone(double f, double ms) {
	tAcc += ms * rate / 1000.0;
	int n = (int)tAcc; tAcc -= n;
	for (int i = 0; i < n; i++) {
		if (nbuf >= cap) { cap = cap ? cap * 2 : 1 << 20; buf = realloc(buf, cap * sizeof(int16_t)); }
		phase += 2 * M_PI * f / rate; humPhase += 2 * M_PI * 50.0 / rate;
		buf[nbuf++] = (int16_t)(8000 * sin(phase) + noise() * noiseAmp + dcOffset + humAmp * sin(humPhase));
	} }
static double v2f(double v) { return 1500 + v * 800.0 / 255.0; }

// test card: 8 vertical colour bars on the top half, grey ramp on the bottom half
static void card(double x, double y, double *r, double *g, double *b) { // x,y in 0..1
	static const int bars[8][3] = {{255,255,255},{255,255,0},{0,255,255},{0,255,0},{255,0,255},{255,0,0},{0,0,255},{0,0,0}};
	if (y < 0.5) { int i = (int)(x * 8); if (i > 7) i = 7; *r = bars[i][0]; *g = bars[i][1]; *b = bars[i][2]; }
	else { *r = *g = *b = x * 255; } }
static void yuv(double r, double g, double b, double *y, double *ry, double *by) {
	*y = 16 + (65.738 * r + 129.057 * g + 25.064 * b) / 256; *ry = 128 + (112.439 * r - 94.154 * g - 18.285 * b) / 256; *by = 128 + (-37.945 * r - 74.494 * g + 112.439 * b) / 256; }
static void scan(double ms, int ch, double y, int width, int kind /*0 r,1 g,2 b,3 Y,4 RY,5 BY*/) {
	(void)ch;
	for (int i = 0; i < width; i++) { double r, g, b, Y, RY, BY, v; card((i + 0.5) / width, y, &r, &g, &b); yuv(r, g, b, &Y, &RY, &BY);
		v = (kind == 0) ? r : (kind == 1) ? g : (kind == 2) ? b : (kind == 3) ? Y : (kind == 4) ? RY : BY; tone(v2f(v), ms / width); } }

static void vis(int code) {
	tone(1900, 300); tone(1200, 10); tone(1900, 300); tone(1200, 30);
	int ones = 0; for (int i = 0; i < 7; i++) { int bit = (code >> i) & 1; ones += bit; tone(bit ? 1100 : 1300, 30); }
	tone((ones & 1) ? 1100 : 1300, 30); tone(1200, 30); }

static void encode(const char *mode) {
	if (!strcmp(mode, "Robot 36")) { vis(8); for (int l = 0; l < 240; l++) { double y = (l + 0.5) / 240; tone(1200, 9); tone(1500, 3); scan(88, 0, y, 320, 3); tone((l & 1) ? 2300 : 1500, 4.5); tone(1900, 1.5); scan(44, 0, y, 160, (l & 1) ? 5 : 4); } }
	else if (!strcmp(mode, "Robot 72")) { vis(12); for (int l = 0; l < 240; l++) { double y = (l + 0.5) / 240; tone(1200, 9); tone(1500, 3); scan(138, 0, y, 320, 3); tone(1500, 4.5); tone(1900, 1.5); scan(69, 0, y, 160, 4); tone(2300, 4.5); tone(1500, 1.5); scan(69, 0, y, 160, 5); } }
	else if (!strcmp(mode, "Martin M1")) { vis(44); for (int l = 0; l < 256; l++) { double y = (l + 0.5) / 256; tone(1200, 4.862); tone(1500, 0.572); scan(146.432, 0, y, 320, 1); tone(1500, 0.572); scan(146.432, 0, y, 320, 2); tone(1500, 0.572); scan(146.432, 0, y, 320, 0); tone(1500, 0.572); } }
	else if (!strcmp(mode, "Scottie S1")) { vis(60); tone(1200, 9); for (int l = 0; l < 256; l++) { double y = (l + 0.5) / 256; tone(1500, 1.5); scan(138.24, 0, y, 320, 1); tone(1500, 1.5); scan(138.24, 0, y, 320, 2); tone(1200, 9); tone(1500, 1.5); scan(138.24, 0, y, 320, 0); } }
	else if (!strcmp(mode, "PD 120")) { vis(95); for (int l = 0; l < 496; l += 2) { double y1 = (l + 0.5) / 496, y2 = (l + 1.5) / 496; tone(1200, 20); tone(1500, 2.08); scan(121.6, 0, y1, 640, 3); scan(121.6, 0, (y1 + y2) / 2, 640, 4); scan(121.6, 0, (y1 + y2) / 2, 640, 5); scan(121.6, 0, y2, 640, 3); } }
	tone(1500, 300); }

static uint8_t img[SSTV_RX_ROWS][SSTV_RX_WIDTH][3];
static int rowsSeen[SSTV_RX_ROWS];
static void px(uint16_t x, uint16_t row, uint8_t r, uint8_t g, uint8_t b) { img[row][x][0] = r; img[row][x][1] = g; img[row][x][2] = b; rowsSeen[row] = 1; }

static int fails;
static void run(const char *mode, double skew, double nAmp, double maxErr) {
	static uint8_t scratch[SSTV_RX_SCRATCH_SIZE];
	nbuf = 0; phase = 0; tAcc = 0; rate = FS * (1.0 + skew); noiseAmp = nAmp;
	memset(img, 0, sizeof(img)); memset(rowsSeen, 0, sizeof(rowsSeen));
	tone(1500, 500); encode(mode);
	sstvRxInit(scratch, px);
	for (size_t i = 0; i < nbuf; i += 160) sstvRxProcess(buf + i, (nbuf - i) < 160 ? (uint32_t)(nbuf - i) : 160, 1);
	sstvRxStatus_t st; sstvRxGetStatus(&st);
	int rows = 0; double err = 0; int n = 0;
	for (int r = 0; r < (int)SSTV_RX_ROWS; r++) { rows += rowsSeen[r];
		for (int x = 4; x < (int)SSTV_RX_WIDTH - 4; x++) { double cr, cg, cb; card((x + 0.5) / SSTV_RX_WIDTH, (r + 0.5) / SSTV_RX_ROWS, &cr, &cg, &cb);
			// skip pixels next to a bar edge / the half-way line (filter smear)
			double fx = (x + 0.5) / SSTV_RX_WIDTH * 8; if (fabs(fx - floor(fx + 0.5)) < 0.12) continue; if (abs(r - 60) < 3) continue;
			err += fabs(img[r][x][0] - cr) + fabs(img[r][x][1] - cg) + fabs(img[r][x][2] - cb); n += 3; } }
	err /= n;
	int ok = (rows >= (int)SSTV_RX_ROWS - 1) && (err < maxErr) && !strcmp(st.modeName, mode);
	printf("%-4s sstv %-10s skew %+.1f%% noise %4.0f: mode '%s' rows %d mean err %.1f\n", ok ? "OK" : "FAIL", mode, skew * 100, nAmp, st.modeName, rows, err);
	if (!ok) fails++;
	if (getenv("SSTV_PPM")) { char fn[64]; snprintf(fn, sizeof(fn), "sstv_%c%c.ppm", mode[0], mode[strlen(mode) - 1]); FILE *f = fopen(fn, "wb"); fprintf(f, "P6 %u %u 255\n", SSTV_RX_WIDTH, SSTV_RX_ROWS); fwrite(img, 1, sizeof(img), f); fclose(f); }
}

// --- dropouts, pictures without a VIS, false starts -----------------------------------
static size_t ms2n(double ms) { return (size_t)(ms * FS / 1000.0); }
static int starts, dones, lastDoneRow; static double firstStartMs; static char doneMode[16];
static sstvRxState_t prevState;
static uint8_t scratch2[SSTV_RX_SCRATCH_SIZE];
// Feeds the buffer like the radio does (20 ms blocks), the status polled every 240 ms. [pauseAt, +pauseLen): audio paused (a beep).
static void feed(double pauseAt, double pauseLen) {
	size_t pa = ms2n(pauseAt) / 160 * 160, pe = pa + ms2n(pauseLen) / 160 * 160;
	memset(img, 0, sizeof(img)); memset(rowsSeen, 0, sizeof(rowsSeen));
	starts = dones = lastDoneRow = 0; firstStartMs = -1; prevState = SSTV_RX_IDLE; doneMode[0] = 0;
	sstvRxInit(scratch2, px);
	for (size_t i = 0, blk = 0; i + 160 <= nbuf; i += 160, blk++) {
		if (pauseLen > 0 && i == pa) { sstvRxSkip((uint32_t)(pe - pa)); i = pe; }
		sstvRxProcess(buf + i, 160, 1);
		if ((blk % 12) != 0) continue;
		sstvRxStatus_t st; sstvRxGetStatus(&st);
		if (st.state == SSTV_RX_RECEIVING && prevState != SSTV_RX_RECEIVING) { starts++; if (firstStartMs < 0) firstStartMs = i * 1000.0 / FS; }
		if (st.state == SSTV_RX_DONE && prevState == SSTV_RX_RECEIVING) { dones++; lastDoneRow = st.row; snprintf(doneMode, sizeof(doneMode), "%s", st.modeName); }
		prevState = st.state;
		sstvRxFinishedTaken(); } }
static void fillNoise(double fromMs, double lenMs, double amp) { // amp 0: silence
	for (size_t i = ms2n(fromMs); i < ms2n(fromMs + lenMs) && i < nbuf; i++) buf[i] = (int16_t)(amp * noise()); }
// mean error of the rows [r0, r1) against the card moved up by 'up' rows
static double cardErr(int r0, int r1, double up) {
	double err = 0; int n = 0;
	for (int r = r0; r < r1; r++) for (int x = 4; x < (int)SSTV_RX_WIDTH - 4; x++) { double cr, cg, cb;
		card((x + 0.5) / SSTV_RX_WIDTH, (r + up + 0.5) / SSTV_RX_ROWS, &cr, &cg, &cb);
		double fx = (x + 0.5) / SSTV_RX_WIDTH * 8; if (fabs(fx - floor(fx + 0.5)) < 0.12) continue; if (fabs(r + up - 60) < 4) continue;
		err += fabs(img[r][x][0] - cr) + fabs(img[r][x][1] - cg) + fabs(img[r][x][2] - cb); n += 3; }
	return n ? err / n : 0; }
static void check(int ok, const char *fmt, const char *mode, double a, double b, double c) {
	printf("%-4s ", ok ? "OK" : "FAIL"); printf(fmt, mode, a, b, c); printf("\n"); if (!ok) fails++; }
static void begin(double skew, double nAmp) { nbuf = 0; phase = 0; tAcc = 0; rate = FS * (1 + skew); noiseAmp = nAmp; }

// Dropout of 'dropMs' in the middle of the picture: the rows after it must be right again
static void dropout(const char *mode, double picMs, double dropMs, double amp, double skew) {
	begin(skew, 300); tone(1500, 500); encode(mode);
	double at = 500 + 910 + picMs * 0.25;
	fillNoise(at, dropMs, amp); feed(0, 0);
	int r0 = (int)((0.25 + (dropMs + 3000) / picMs) * 120); if (r0 > 110) r0 = 110;
	double e1 = cardErr(0, 28, 0), e2 = cardErr(r0, 119, 0);
	check(starts == 1 && e1 < 15 && e2 < 15 && lastDoneRow >= 118, "sstv dropout %-10s %5.0f ms: err before %.1f, after %.1f", mode, dropMs, e1, e2); }

// The first 'cut' part of the picture (and the VIS) is missing
static void noVis(const char *mode, double picMs, double cut, double nAmp, double skew) {
	begin(skew, nAmp); encode(mode);
	double c = 910 + picMs * cut; fillNoise(0, c, 5000); feed(0, 0);
	double best = 999, up = 0; int last = (int)(120 * (1 - cut)) - 12;
	for (double u = cut * 120; u < cut * 120 + 12; u += 0.5) { double e = cardErr(2, last, u); if (e < best) { best = e; up = u; } }
	check(starts == 1 && best < 20, "sstv no VIS  %-10s started %.0f ms after the signal, err %.1f (rows up %.1f)", mode, firstStartMs - c, best, up); }

static void falseStarts(const char *name, double lpf) { // 5 min of noise, white or low-passed
	begin(0, 0); tone(1500, 300000); double y = 0;
	for (size_t i = 0; i < nbuf; i++) { y += lpf * (noise() * 5000 - y); buf[i] = (int16_t)(y / sqrt(lpf / (2 - lpf))); }
	feed(0, 0); check(starts == 0, "sstv false starts in 5 min of %s: %.0f", name, starts, 0, 0); }

static void packets(void) { // AFSK 1200: flags then random bits, 100 packets
	begin(0, 300); double f = 1200;
	for (int p = 0; p < 100; p++) { int ones = 0;
		for (int b = 0; b < 600 + 1500; b++) { int bit;
			if (b < 600) bit = ((b % 8) != 0) && ((b % 8) != 7); else { rngState = rngState * 1103515245u + 12345u; bit = (rngState >> 16) & 1; if (ones == 5) bit = 0; ones = bit ? ones + 1 : 0; }
			if (!bit) f = 3400 - f;
			tone(f, 1000.0 / 1200); }
		tone(1900, 200); }
	feed(0, 0); check(starts == 0, "sstv false starts in 100 %s: %.0f", "APRS packets", starts, 0, 0); }

static void robustness(void) {
	static const struct { const char *m; double ms; } t[] = { { "Robot 36", 36000 }, { "Robot 72", 72000 }, { "Martin M1", 114290 }, { "Scottie S1", 109624 }, { "PD 120", 126103 } };
	for (unsigned i = 0; i < 5; i++) { dropout(t[i].m, t[i].ms, 3000, 5000, 0.0001); dropout(t[i].m, t[i].ms, 12000, 5000, 0.002); dropout(t[i].m, t[i].ms, 8000, 0, -0.001); }
	dropout("PD 120", 126103, 25000, 5000, 0.001);
	for (unsigned i = 0; i < 5; i++) { noVis(t[i].m, t[i].ms, 0, 300, 0.001); noVis(t[i].m, t[i].ms, 0.3, 1000, -0.002); }

	// audio paused by a beep: 700 ms
	begin(0, 300); encode("Robot 36"); feed(10000, 700);
	double e = cardErr(40, 119, 0); check(starts == 1 && e < 15, "sstv paused   %-10s %.0f ms: err after %.1f", "Robot 36", 700, e, 0);

	// signal gone for good: finished after 30 s, the noise is not counted
	begin(0, 300); encode("PD 120"); nbuf = ms2n(50000); tone(1500, 45000); fillNoise(50000, 45000, 5000); feed(0, 0);
	check(dones == 1 && lastDoneRow >= 44 && lastDoneRow <= 50, "sstv lost     %-10s finished %.0f, last row %.0f", "PD 120", dones, lastDoneRow, 0);

	// signal gone, then another picture in another mode while the first one is still waited for
	begin(0, 300); encode("PD 120"); nbuf = ms2n(50000); tone(1500, 5000); fillNoise(50000, 5000, 5000); encode("Robot 36"); tone(1500, 1000); feed(0, 0);
	e = cardErr(0, 119, 0); check(starts == 2 && dones == 2 && !strcmp(doneMode, "Robot 36") && e < 15, "sstv next     %-10s with VIS: finished %.0f, err %.1f", "Robot 36", dones, e, 0);
	begin(0, 300); encode("PD 120"); nbuf = ms2n(50000); encode("Robot 36"); fillNoise(50000, 5000, 5000); tone(1500, 40000); feed(0, 0);
	check(starts == 2 && dones == 2 && !strcmp(doneMode, "Robot 36"), "sstv next     %-10s without VIS: finished %.0f, last row %.0f", "Robot 36", dones, lastDoneRow, 0);

	falseStarts("white noise", 1.0); falseStarts("low-passed noise", 0.5); falseStarts("rumbling noise", 0.2); packets(); }

int main(void) {
	if (getenv("SSTV_SWEEP")) { for (double n = 1000; n <= 5000; n += 500) { noVis("Robot 36", 36000, 0.1, n, 0); noVis("Martin M1", 114290, 0.1, n, 0); noVis("PD 120", 126103, 0.1, n, 0); } return 0; }
	robustness();
	const char *m[] = { "Robot 36", "Robot 72", "Martin M1", "Scottie S1", "PD 120" };
	for (unsigned i = 0; i < 5; i++) run(m[i], 0, 0, 12);
	for (unsigned i = 0; i < 5; i++) run(m[i], 0.002, 300, 20);
	run("Robot 36", -0.003, 600, 25);
	// Noisier audio (the VIS was never found on radio audio with the old 11 tap filter), DC offset, hum
	run("Robot 36", 0.001, 1500, 30);
	run("Martin M1", -0.001, 1500, 30);
	dcOffset = 4000; run("Robot 36", 0, 300, 25); dcOffset = 0;
	humAmp = 4000; run("Robot 36", 0, 300, 25); humAmp = 0;
	printf(fails ? "FAILED: %d\n" : "ALL PASSED\n", fails);
	return fails; }
