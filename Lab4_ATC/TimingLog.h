// Execution time logging used for the report's performance measurements.
// Writes one CSV line per cycle (cycle, aircraft, exec_ms) and prints
// best / average / worst case when the object is destroyed.
#pragma once
#include <cstdio>
#include <cstdint>
#include <sys/neutrino.h>
#include <sys/syspage.h>
#include <inttypes.h>

class TimingLog {
public:
	TimingLog(const char* taskName, const char* csvPath) : name(taskName) {
		cps = SYSPAGE_ENTRY(qtime)->cycles_per_sec;
		file = std::fopen(csvPath, "w");
		if (file == nullptr) {
			perror("TimingLog: fopen");
		} else {
			std::fprintf(file, "cycle,aircraft,exec_ms\n");
		}
	}

	~TimingLog() {
		if (count > 0) {
			std::printf("[timing] %s: %d cycles, best %.3f ms, avg %.3f ms, worst %.3f ms (at %d aircraft)\n",
			            name, count, best, total / count, worst, worstAircraft);
		}
		if (file != nullptr) std::fclose(file);
	}

	void start() { t0 = ClockCycles(); }

	void stop(int aircraft) {
		double ms = (double)(ClockCycles() - t0) * 1000.0 / (double)cps;
		if (count == 0 || ms < best) best = ms;
		if (count == 0 || ms > worst) { worst = ms; worstAircraft = aircraft; }
		total += ms;
		++count;
		if (file != nullptr) {
			std::fprintf(file, "%d,%d,%.3f\n", count, aircraft, ms);
			std::fflush(file);
		}
	}

private:
	const char* name;
	FILE* file = nullptr;
	uint64_t cps = 1;
	uint64_t t0 = 0;
	int count = 0;
	int worstAircraft = 0;
	double best = 0, worst = 0, total = 0;
};
