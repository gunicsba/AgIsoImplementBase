// The template machine as a PC program, a virtual implement on a CANlink hub or adapter. --help tells the options.
#include "keyboard.hpp"
#include "machine.hpp"

#include "agiso_implement/implement_runtime.hpp"
#include "isobus/hardware_integration/available_can_drivers.hpp"
#include "isobus/hardware_integration/can_hardware_interface.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <string>
#include <thread>

namespace
{
	std::atomic_bool running{ true };

	constexpr const char *HELP = "TemplateMachine [host:port] [--speed km/h] [--id number]\n"
	                             "  host:port     the CANlink hub or adapter, 127.0.0.1:30002 if you leave it out\n"
	                             "  --speed 10    works on the spot as if it moved at 10 km/h, until the tractor really moves\n"
	                             "  --id 2        for a second machine on the same bus, 1 to 2097151\n";

	struct Options
	{
		std::string bus = "127.0.0.1:30002";
		std::optional<float> speed_kmh; ///< Empty: not simulated
		std::uint32_t id = 1;
	};

	bool read_number(const char *text, double least, double most, double &value)
	{
		char *end = nullptr;
		value = std::strtod(text, &end);
		return (end != text) && ('\0' == *end) && (value >= least) && (value <= most);
	}

	bool read_options(int argc, char **argv, Options &options)
	{
		for (int i = 1; i < argc; i++)
		{
			const std::string option = argv[i];
			double value = 0;
			if (("--speed" == option) && (i + 1 < argc) && read_number(argv[i + 1], 0, 50, value))
			{
				options.speed_kmh = static_cast<float>(value);
				i++;
			}
			else if (("--id" == option) && (i + 1 < argc) && read_number(argv[i + 1], 1, 0x1FFFFF, value))
			{
				options.id = static_cast<std::uint32_t>(value);
				i++;
			}
			else if (!option.empty() && ('-' != option[0]))
			{
				options.bus = option;
			}
			else
			{
				return false;
			}
		}
		return true;
	}

	class PcHal : public Hal
	{
	public:
		void set_section_valve(std::size_t index, bool open) override
		{
			if (open != isOpen[index])
			{
				isOpen[index] = open;
				std::cout << "Section " << index + 1 << (open ? " OPEN" : " closed") << std::endl;
			}
		}
		bool get_work_switch() override { return lowered; }

		bool lowered = true;

	private:
		bool isOpen[Machine::SECTIONS] = {};
	};

	/// The template with an identity of its own, so that several of them can run
	class VirtualMachine : public Machine
	{
	public:
		VirtualMachine(Hal &hal, std::uint32_t idToUse) :
		  Machine(hal), number(idToUse) {}

		agiso::Identity identity() const override
		{
			agiso::Identity id = Machine::identity();
			id.identityNumber = number;
			id.serialNumber = std::to_string(number);
			return id;
		}

	private:
		const std::uint32_t number;
	};

	void simulate(agiso::ImplementRuntime &runtime, std::optional<float> kmh)
	{
		if (!runtime.simulate_speed(kmh))
		{
			std::cout << "Not while the machine moves or works. Press STOP on the terminal first" << std::endl;
		}
		else if (kmh.has_value())
		{
			std::cout << "Simulated speed " << kmh.value() << " km/h" << std::endl;
		}
		else
		{
			std::cout << "Simulated speed off" << std::endl;
		}
	}

	void on_key(int key, PcHal &hal, agiso::ImplementRuntime &runtime)
	{
		const std::optional<float> speed = runtime.get_simulated_speed();
		switch (key)
		{
			case 'w':
			case 'W':
				hal.lowered = !hal.lowered;
				std::cout << (hal.lowered ? "Lowered" : "Lifted") << std::endl;
				break;
			case '+':
				simulate(runtime, std::min(speed.value_or(0.0f) + 1.0f, 50.0f));
				break;
			case '-':
				simulate(runtime, std::max(speed.value_or(0.0f) - 1.0f, 0.0f));
				break;
			case 's':
			case 'S':
				simulate(runtime, speed.has_value() ? std::nullopt : std::optional<float>(10.0f));
				break;
			case 'q':
			case 'Q':
				running = false;
				break;
			default:
				break;
		}
	}
}

int main(int argc, char **argv)
{
	Options options;
	if (!read_options(argc, argv, options))
	{
		std::cout << HELP;
		return 1;
	}
	std::signal(SIGINT, [](int) { running = false; });
	keep_console_running();
	auto driver = std::make_shared<isobus::ProemionCANLinkInterface>(options.bus);
	isobus::CANHardwareInterface::set_number_of_can_channels(1);
	isobus::CANHardwareInterface::assign_can_channel_frame_handler(0, driver);
	if (!isobus::CANHardwareInterface::start() || !driver->get_is_valid())
	{
		std::cout << "No connection to the CAN bus at " << options.bus << ". Is the hub running?" << std::endl;
		return 1;
	}
	int result = 0;
	{
		PcHal hal;
		VirtualMachine machine(hal, options.id);
		agiso::ImplementRuntime runtime(machine);
		if (runtime.start(0))
		{
			Keyboard keyboard;
			std::cout << "Running on " << options.bus << ", machine " << options.id << std::endl;
			if (options.speed_kmh.has_value())
			{
				simulate(runtime, options.speed_kmh);
			}
			else
			{
				std::cout << "START needs a tractor speed on the bus, or a simulated one" << std::endl;
			}
			std::cout << "Keys: W lift and lower, S simulated speed on and off, + and - change it, Q quit. START and STOP are on the terminal" << std::endl;
			while (running)
			{
				on_key(keyboard.read(), hal, runtime);
				const bool simulated = runtime.get_simulated_speed().has_value();
				runtime.update();
				if (simulated && !runtime.get_simulated_speed().has_value())
				{
					std::cout << "The tractor moves, simulated speed off" << std::endl;
				}
				std::this_thread::sleep_for(std::chrono::milliseconds(20));
			}
		}
		else
		{
			for (const auto &error : runtime.get_errors())
			{
				std::cout << "Missing: " << error << std::endl;
			}
			result = 1;
		}
	}
	isobus::CANHardwareInterface::stop();
	return result;
}
