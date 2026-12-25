/* A SoapySDR device without hardware, for tests: driver=duplextest
 *
 * Arguments:
 *  duplex=full|half|rx|tx  the directions it has; half: one stream at a time (default full)
 *  time=0|1                received samples carry a time stamp (default 1)
 *  says=0|1                what the driver answers when asked for hardware time (default as time)
 *
 * It delivers zeros and takes samples at the sample rate, in real time. The settings rx_samples,
 * tx_samples, tx_timed (writes with a time stamp), underflows, rx_starts, tx_starts and refused
 * (streams refused while the other one ran) are counters.
 */

#include <algorithm>
#include <chrono>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <SoapySDR/Device.hpp>
#include <SoapySDR/Errors.hpp>
#include <SoapySDR/Formats.hpp>
#include <SoapySDR/Logger.hpp>
#include <SoapySDR/Registry.hpp>

#define MTU		1024		/* samples */
#define TX_BUFFER	0.05		/* seconds of samples that the device holds */
#define RX_BUFFER	0.25

typedef std::chrono::steady_clock timer;

class DuplexTest : public SoapySDR::Device
{
public:
	explicit DuplexTest(const SoapySDR::Kwargs &args)
	{
		duplex = value(args, "duplex", "full");
		time = value(args, "time", "1") == "1";
		says = value(args, "says", time ? "1" : "0") == "1";
	}

	~DuplexTest(void) override
	{
		SoapySDR::logf(SOAPY_SDR_INFO, "duplextest: rx %lld samples in %d starts, tx %lld samples (%lld writes timed) in %d starts, %lld underflows, %d streams refused",
			streams[SOAPY_SDR_RX].total, streams[SOAPY_SDR_RX].starts, streams[SOAPY_SDR_TX].total, timed, streams[SOAPY_SDR_TX].starts, underflows, refused);
	}

	std::string getDriverKey(void) const override { return "duplextest"; }
	std::string getHardwareKey(void) const override { return duplex; }

	size_t getNumChannels(const int direction) const override
	{
		return duplex != ((direction == SOAPY_SDR_RX) ? "tx" : "rx");
	}

	bool getFullDuplex(const int, const size_t) const override { return duplex == "full"; }
	bool hasHardwareTime(const std::string &) const override { return says; }

	std::vector<std::string> getStreamFormats(const int, const size_t) const override { return { SOAPY_SDR_CF32 }; }

	SoapySDR::Stream *setupStream(const int direction, const std::string &, const std::vector<size_t> &, const SoapySDR::Kwargs &) override
	{
		return reinterpret_cast<SoapySDR::Stream *>(&streams[direction]);
	}

	void closeStream(SoapySDR::Stream *) override { }
	size_t getStreamMTU(SoapySDR::Stream *) const override { return MTU; }

	int activateStream(SoapySDR::Stream *handle, const int, const long long, const size_t) override
	{
		std::lock_guard<std::mutex> guard(lock);
		int direction = direction_of(handle);

		if (duplex == "half" && streams[!direction].active) {
			refused++;
			return SOAPY_SDR_STREAM_ERROR;
		}
		streams[direction].active = true;
		streams[direction].starts++;
		streams[direction].count = 0;
		streams[direction].start = timer::now();
		return 0;
	}

	int deactivateStream(SoapySDR::Stream *handle, const int, const long long) override
	{
		std::lock_guard<std::mutex> guard(lock);

		streams[direction_of(handle)].active = false;
		return 0;
	}

	int readStream(SoapySDR::Stream *, void *const *buffs, const size_t wanted, int &flags, long long &time_ns, const long timeout_us) override
	{
		stream &rx = streams[SOAPY_SDR_RX];
		timer::time_point end = timer::now() + std::chrono::microseconds(timeout_us);
		size_t num = std::min(wanted, (size_t)MTU);

		while (true) {
			{
				std::lock_guard<std::mutex> guard(lock);
				long long waiting = passed(rx) - rx.count;

				if (!rx.active)
					return SOAPY_SDR_STREAM_ERROR;
				if (waiting > (long long)(RX_BUFFER * rate)) {
					rx.count += waiting;
					return SOAPY_SDR_OVERFLOW;
				}
				if (waiting >= (long long)num) {
					flags = time ? SOAPY_SDR_HAS_TIME : 0;
					time_ns = (long long)(rx.count * 1e9 / rate);
					memset(buffs[0], 0, num * 2 * sizeof(float));
					rx.count += num;
					rx.total += num;
					return num;
				}
			}
			if (timer::now() >= end)
				return SOAPY_SDR_TIMEOUT;
			std::this_thread::sleep_for(std::chrono::microseconds(100));
		}
	}

	int writeStream(SoapySDR::Stream *, const void *const *, const size_t wanted, int &flags, const long long, const long timeout_us) override
	{
		stream &tx = streams[SOAPY_SDR_TX];
		timer::time_point end = timer::now() + std::chrono::microseconds(timeout_us);
		size_t num = std::min(wanted, (size_t)MTU);

		while (true) {
			{
				std::lock_guard<std::mutex> guard(lock);
				long long ahead = tx.count - passed(tx);

				if (!tx.active)
					return SOAPY_SDR_STREAM_ERROR;
				if (ahead < 0) {
					if (tx.count)
						underflows++;
					tx.count -= ahead;
					ahead = 0;
				}
				if (ahead + (long long)num <= (long long)(TX_BUFFER * rate)) {
					tx.count += num;
					tx.total += num;
					timed += (flags & SOAPY_SDR_HAS_TIME) != 0;
					return num;
				}
			}
			if (timer::now() >= end)
				return SOAPY_SDR_TIMEOUT;
			std::this_thread::sleep_for(std::chrono::microseconds(100));
		}
	}

	std::string readSetting(const std::string &key) const override
	{
		std::lock_guard<std::mutex> guard(lock);

		if (key == "rx_samples")
			return std::to_string(streams[SOAPY_SDR_RX].total);
		if (key == "tx_samples")
			return std::to_string(streams[SOAPY_SDR_TX].total);
		if (key == "rx_starts")
			return std::to_string(streams[SOAPY_SDR_RX].starts);
		if (key == "tx_starts")
			return std::to_string(streams[SOAPY_SDR_TX].starts);
		if (key == "tx_timed")
			return std::to_string(timed);
		if (key == "underflows")
			return std::to_string(underflows);
		if (key == "refused")
			return std::to_string(refused);
		return "";
	}

	std::vector<std::string> listAntennas(const int direction, const size_t) const override
	{
		return { (direction == SOAPY_SDR_RX) ? "RX" : "TX" };
	}

	std::string getAntenna(const int direction, const size_t) const override { return (direction == SOAPY_SDR_RX) ? "RX" : "TX"; }
	void setGain(const int direction, const size_t, const double gain) override { gains[direction] = gain; }
	double getGain(const int direction, const size_t) const override { return gains[direction]; }
	SoapySDR::Range getGainRange(const int, const size_t) const override { return SoapySDR::Range(0, 60, 1); }
	void setFrequency(const int direction, const size_t, const double frequency, const SoapySDR::Kwargs &) override { frequencies[direction] = frequency; }
	double getFrequency(const int direction, const size_t) const override { return frequencies[direction]; }
	SoapySDR::RangeList getFrequencyRange(const int, const size_t) const override { return { SoapySDR::Range(1e6, 6e9) }; }
	void setSampleRate(const int, const size_t, const double value) override { rate = value; }
	double getSampleRate(const int, const size_t) const override { return rate; }
	SoapySDR::RangeList getSampleRateRange(const int, const size_t) const override { return { SoapySDR::Range(100e3, 20e6) }; }
	void setBandwidth(const int, const size_t, const double value) override { bandwidth = value; }
	double getBandwidth(const int, const size_t) const override { return bandwidth; }

private:
	struct stream {
		bool			active = false;
		long long		count = 0;	/* samples since the start */
		long long		total = 0;
		int			starts = 0;
		timer::time_point	start;
	};

	static std::string value(const SoapySDR::Kwargs &args, const char *key, const char *preset)
	{
		return args.count(key) ? args.at(key) : preset;
	}

	int direction_of(SoapySDR::Stream *handle) const
	{
		return reinterpret_cast<stream *>(handle) == &streams[SOAPY_SDR_RX] ? SOAPY_SDR_RX : SOAPY_SDR_TX;
	}

	long long passed(const stream &s) const
	{
		return (long long)(std::chrono::duration<double>(timer::now() - s.start).count() * rate);
	}

	mutable std::mutex	lock;
	std::string		duplex;
	bool			time, says;
	stream			streams[2];
	double			gains[2] = { 0, 0 }, frequencies[2] = { 0, 0 };
	double			rate = 1e6, bandwidth = 1e6;
	long long		timed = 0, underflows = 0;
	int			refused = 0;
};

static SoapySDR::KwargsList find_test(const SoapySDR::Kwargs &args)
{
	SoapySDR::Kwargs found(args);

	found["label"] = "test device";
	return { found };
}

static SoapySDR::Device *make_test(const SoapySDR::Kwargs &args)
{
	return new DuplexTest(args);
}

static SoapySDR::Registry registration("duplextest", &find_test, &make_test, SOAPY_SDR_ABI_VERSION);
