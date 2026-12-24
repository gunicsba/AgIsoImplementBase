// The template machine as a PC program:  TemplateMachine [host:port]   (default 127.0.0.1:30002, a CANlink hub)
#include "machine.hpp"

#include "agiso_implement/implement_runtime.hpp"
#include "isobus/hardware_integration/available_can_drivers.hpp"
#include "isobus/hardware_integration/can_hardware_interface.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <thread>

namespace
{
	std::atomic_bool running{ true };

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
		bool get_work_switch() override { return true; }

	private:
		bool isOpen[Machine::SECTIONS] = {};
	};
}

int main(int argc, char **argv)
{
	std::signal(SIGINT, [](int) { running = false; });
	auto driver = std::make_shared<isobus::ProemionCANLinkInterface>(argc > 1 ? argv[1] : "127.0.0.1:30002");
	isobus::CANHardwareInterface::set_number_of_can_channels(1);
	isobus::CANHardwareInterface::assign_can_channel_frame_handler(0, driver);
	if (!isobus::CANHardwareInterface::start() || !driver->get_is_valid())
	{
		std::cout << "No connection to the CAN bus" << std::endl;
		return 1;
	}
	int result = 0;
	{
		PcHal hal;
		Machine machine(hal);
		agiso::ImplementRuntime runtime(machine);
		if (runtime.start(0))
		{
			std::cout << "Running, Ctrl+C stops it" << std::endl;
			while (running)
			{
				runtime.update();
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
