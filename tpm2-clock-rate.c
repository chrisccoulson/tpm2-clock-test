/*
 * tpm2-clock-rate - measure the tick rate of the TPM clock.
 *
 * Repeatedly issues TPM2_ReadClock and compares the advance of the TPM's Clock
 * value against the host's CLOCK_MONOTONIC over the same interval, yielding the
 * TPM clock rate in ticks per second.
 *
 * The TPM 2.0 specification defines Clock as a count of milliseconds during
 * which the TPM has been powered, so a perfectly accurate TPM ticks at
 * NOMINAL_RATE ticks per second and the deviation from that is a measure of the
 * TPM oscillator's error (relative to the host clock, which is assumed good).
 */

#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <getopt.h>
#include <inttypes.h>
#include <limits.h>
#include <math.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <tss2/tss2_esys.h>
#include <tss2/tss2_rc.h>
#include <tss2/tss2_tctildr.h>

#define DEFAULT_DEVICE "/dev/tpmrm0"
#define DEFAULT_PERIOD 10.0
#define NOMINAL_RATE 1000.0

static volatile sig_atomic_t stop_requested;

static void
handle_signal(int sig)
{
    (void) sig;
    stop_requested = 1;
}

/* A single TPM2_ReadClock result, paired with the host time it was taken at. */
struct reading {
    uint64_t clock;         /* TPM Clock, in ticks */
    uint32_t reset_count;
    uint32_t restart_count;
    bool safe;
    struct timespec host;   /* CLOCK_MONOTONIC, midpoint of the command */
};

/* Running min / max / mean / variance, accumulated with Welford's algorithm. */
struct stats {
    unsigned long n;
    double min;
    double max;
    double mean;
    double m2;
};

static void
stats_add(struct stats *s, double x)
{
    double delta;

    if (s->n == 0 || x < s->min)
        s->min = x;
    if (s->n == 0 || x > s->max)
        s->max = x;

    s->n++;
    delta = x - s->mean;
    s->mean += delta / (double) s->n;
    s->m2 += delta * (x - s->mean);
}

static double
stats_stddev(const struct stats *s)
{
    if (s->n < 2)
        return NAN;
    return sqrt(s->m2 / (double) (s->n - 1));
}

static double
timespec_diff(const struct timespec *a, const struct timespec *b)
{
    return (double) (a->tv_sec - b->tv_sec) +
           (double) (a->tv_nsec - b->tv_nsec) / 1e9;
}

static void
timespec_add_ns(struct timespec *ts, uint64_t ns)
{
    ts->tv_sec += (time_t) (ns / 1000000000ULL);
    ts->tv_nsec += (long) (ns % 1000000000ULL);
    if (ts->tv_nsec >= 1000000000L) {
        ts->tv_nsec -= 1000000000L;
        ts->tv_sec++;
    }
}

/*
 * Sleep until the absolute CLOCK_MONOTONIC deadline. Using an absolute deadline
 * keeps the measurement period free of the drift that would accumulate if each
 * iteration slept for a relative interval. Returns false if interrupted by a
 * signal or on error.
 */
static bool
sleep_until(const struct timespec *deadline)
{
    for (;;) {
        int rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, deadline, NULL);

        if (rc == 0)
            return true;
        if (rc == EINTR) {
            if (stop_requested)
                return false;
            continue;
        }
        fprintf(stderr, "clock_nanosleep failed: %s\n", strerror(rc));
        return false;
    }
}

/*
 * Issue TPM2_ReadClock, bracketing it with host timestamps and recording the
 * midpoint. The command takes a non-negligible and variable amount of time, so
 * attributing the TPM value to the middle of the command halves the resulting
 * timing uncertainty compared to timestamping either edge.
 */
static bool
read_clock(ESYS_CONTEXT *esys, struct reading *out)
{
    TPMS_TIME_INFO *current_time = NULL;
    struct timespec before, after;
    TSS2_RC rc;

    clock_gettime(CLOCK_MONOTONIC, &before);
    rc = Esys_ReadClock(esys, ESYS_TR_NONE, ESYS_TR_NONE, ESYS_TR_NONE,
                        &current_time);
    clock_gettime(CLOCK_MONOTONIC, &after);

    if (rc != TSS2_RC_SUCCESS) {
        fprintf(stderr, "Esys_ReadClock failed: %s\n", Tss2_RC_Decode(rc));
        return false;
    }

    out->clock = current_time->clockInfo.clock;
    out->reset_count = current_time->clockInfo.resetCount;
    out->restart_count = current_time->clockInfo.restartCount;
    out->safe = current_time->clockInfo.safe == TPM2_YES;
    out->host = before;
    timespec_add_ns(&out->host,
                    (uint64_t) (timespec_diff(&after, &before) * 5e8));

    free(current_time);
    return true;
}

static void
print_stats(const struct stats *s, double nominal)
{
    double stddev = stats_stddev(s);

    printf("\n%lu measurement%s:\n", s->n, s->n == 1 ? "" : "s");
    printf("  min:    %12.3f ticks/s\n", s->min);
    printf("  max:    %12.3f ticks/s\n", s->max);
    printf("  mean:   %12.3f ticks/s\n", s->mean);
    if (isnan(stddev))
        printf("  stddev:          n/a (need at least 2 measurements)\n");
    else
        printf("  stddev: %12.3f ticks/s\n", stddev);
    printf("  mean deviation from nominal %.0f ticks/s: %+.1f ppm\n",
           nominal, (s->mean - nominal) / nominal * 1e6);
}

static void
usage(FILE *f, const char *prog)
{
    fprintf(f,
        "Usage: %s [OPTIONS]\n"
        "\n"
        "Measure the tick rate of the TPM clock, in ticks per second, by\n"
        "comparing the advance of the value reported by TPM2_ReadClock against\n"
        "the host's monotonic clock.\n"
        "\n"
        "Options:\n"
        "  -d, --device PATH   TPM device to use (default: %s)\n"
        "  -p, --period SECS   measurement period in seconds (default: %.1f).\n"
        "                      The TPM clock has a resolution of one tick, so\n"
        "                      longer periods give more accurate results\n"
        "  -n, --count N       make N measurements, print statistics and exit.\n"
        "                      If omitted, run until interrupted\n"
        "  -h, --help          show this help and exit\n"
        "\n"
        "Statistics are also printed on SIGINT.\n",
        prog, DEFAULT_DEVICE, DEFAULT_PERIOD);
}

int
main(int argc, char *argv[])
{
    static const struct option long_opts[] = {
        { "device", required_argument, NULL, 'd' },
        { "period", required_argument, NULL, 'p' },
        { "count",  required_argument, NULL, 'n' },
        { "help",   no_argument,       NULL, 'h' },
        { NULL,     0,                 NULL, 0   },
    };
    const char *device = DEFAULT_DEVICE;
    double period = DEFAULT_PERIOD;
    unsigned long count = 0;    /* 0 means run continuously */
    char tcti_conf[PATH_MAX + sizeof("device:")];
    TSS2_TCTI_CONTEXT *tcti = NULL;
    ESYS_CONTEXT *esys = NULL;
    struct sigaction sa;
    struct stats st = { 0 };
    struct reading prev, cur;
    struct timespec deadline;
    uint64_t period_ns;
    unsigned long done = 0;
    int ret = EXIT_FAILURE;
    TSS2_RC rc;
    int opt, n;

    while ((opt = getopt_long(argc, argv, "d:p:n:h", long_opts, NULL)) != -1) {
        char *end;

        switch (opt) {
        case 'd':
            device = optarg;
            break;
        case 'p':
            errno = 0;
            period = strtod(optarg, &end);
            if (errno != 0 || end == optarg || *end != '\0' ||
                !isfinite(period) || period <= 0.0) {
                fprintf(stderr, "invalid period: %s\n", optarg);
                return EXIT_FAILURE;
            }
            break;
        case 'n':
            errno = 0;
            count = strtoul(optarg, &end, 10);
            if (errno != 0 || end == optarg || *end != '\0' || count == 0) {
                fprintf(stderr, "invalid count: %s\n", optarg);
                return EXIT_FAILURE;
            }
            break;
        case 'h':
            usage(stdout, argv[0]);
            return EXIT_SUCCESS;
        default:
            usage(stderr, argv[0]);
            return EXIT_FAILURE;
        }
    }

    if (optind < argc) {
        fprintf(stderr, "unexpected argument: %s\n", argv[optind]);
        usage(stderr, argv[0]);
        return EXIT_FAILURE;
    }

    period_ns = (uint64_t) (period * 1e9 + 0.5);
    if (period_ns == 0) {
        fprintf(stderr, "period is too small\n");
        return EXIT_FAILURE;
    }

    n = snprintf(tcti_conf, sizeof(tcti_conf), "device:%s", device);
    if (n < 0 || (size_t) n >= sizeof(tcti_conf)) {
        fprintf(stderr, "device path is too long\n");
        return EXIT_FAILURE;
    }

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = handle_signal;
    /* No SA_RESTART: clock_nanosleep must return so the loop can stop. */
    if (sigaction(SIGINT, &sa, NULL) != 0 ||
        sigaction(SIGTERM, &sa, NULL) != 0) {
        fprintf(stderr, "sigaction failed: %s\n", strerror(errno));
        return EXIT_FAILURE;
    }

    rc = Tss2_TctiLdr_Initialize(tcti_conf, &tcti);
    if (rc != TSS2_RC_SUCCESS) {
        fprintf(stderr, "cannot initialize TCTI \"%s\": %s\n", tcti_conf,
                Tss2_RC_Decode(rc));
        return EXIT_FAILURE;
    }

    rc = Esys_Initialize(&esys, tcti, NULL);
    if (rc != TSS2_RC_SUCCESS) {
        fprintf(stderr, "cannot initialize ESYS context: %s\n",
                Tss2_RC_Decode(rc));
        goto out_tcti;
    }

    if (!read_clock(esys, &prev))
        goto out_esys;

    printf("Measuring TPM clock on %s over %g s periods", device, period);
    if (count != 0)
        printf(", %lu measurement%s", count, count == 1 ? "" : "s");
    printf("\nInitial clock: %" PRIu64 " ticks (resetCount %" PRIu32
           ", restartCount %" PRIu32 ", safe %s)\n",
           prev.clock, prev.reset_count, prev.restart_count,
           prev.safe ? "yes" : "no");
    fflush(stdout);

    /*
     * Each measurement window ends where the previous one began, so a single
     * TPM2_ReadClock per period is enough and no time goes unmeasured.
     */
    clock_gettime(CLOCK_MONOTONIC, &deadline);

    while (!stop_requested && (count == 0 || done < count)) {
        double elapsed, rate;
        uint64_t ticks;

        timespec_add_ns(&deadline, period_ns);
        if (!sleep_until(&deadline))
            break;

        if (!read_clock(esys, &cur))
            goto out_esys;

        /*
         * Clock is only guaranteed to be written to NV periodically, so it can
         * move backwards over a TPM reset. Such a sample says nothing about the
         * tick rate; drop it and restart from the new reading.
         */
        if (cur.reset_count != prev.reset_count ||
            cur.restart_count != prev.restart_count ||
            cur.clock < prev.clock) {
            fprintf(stderr,
                    "warning: TPM clock discontinuity (clock %" PRIu64 " -> %"
                    PRIu64 ", resetCount %" PRIu32 " -> %" PRIu32
                    ", restartCount %" PRIu32 " -> %" PRIu32
                    "); discarding measurement\n",
                    prev.clock, cur.clock, prev.reset_count, cur.reset_count,
                    prev.restart_count, cur.restart_count);
            prev = cur;
            continue;
        }

        elapsed = timespec_diff(&cur.host, &prev.host);
        ticks = cur.clock - prev.clock;
        rate = (double) ticks / elapsed;
        stats_add(&st, rate);
        prev = cur;
        done++;

        printf("[%lu] %" PRIu64 " ticks in %.6f s: %.3f ticks/s\n",
               done, ticks, elapsed, rate);
        fflush(stdout);
    }

    if (st.n > 0)
        print_stats(&st, NOMINAL_RATE);
    else if (stop_requested)
        printf("\nInterrupted before any measurement completed\n");

    ret = EXIT_SUCCESS;

out_esys:
    Esys_Finalize(&esys);
out_tcti:
    Tss2_TctiLdr_Finalize(&tcti);
    return ret;
}
