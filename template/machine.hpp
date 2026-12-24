// The template machine: copy this folder, then go through every "CHANGE:".
// It has four section valves, a work switch and a rate that the operator or a prescription map sets.
#pragma once
#include "agiso_implement/implement.hpp"

#include <map>

// CHANGE: the inputs and outputs of your board. One class implements it on the ECU, another one on the PC.
class Hal
{
public:
	virtual ~Hal() = default;
	virtual void set_section_valve(std::size_t index, bool open) = 0;
	virtual bool get_work_switch() = 0; // true: in the working position
};

class Machine : public agiso::Implement
{
public:
	explicit Machine(Hal &halToUse) :
	  hal(halToUse) {}

	// Mandatory
	agiso::Identity identity() const override;
	agiso::Capabilities capabilities() const override;
	void enter_safe_state(agiso::SafeReason reason) override;
	void tick(const agiso::Inputs &in) override;

	// The machine
	agiso::Geometry geometry() const override;
	bool read_work_switch() override;

	// Virtual Terminal
	void on_start(agiso::ImplementRuntime &runtimeToUse) override;
	agiso::ObjectPool object_pool(const std::string &language) const override;
	void on_vt_connected() override;
	void on_vt_event(const agiso::VtEvent &event) override;

	// Task Controller
	bool extend_ddop(isobus::DeviceDescriptorObjectPool &pool, const std::string &language) const override;
	bool tc_read(std::uint16_t element, std::uint16_t ddi, std::int32_t &value) override;
	bool tc_write(std::uint16_t element, std::uint16_t ddi, std::int32_t value) override;

	static constexpr std::size_t SECTIONS = 4; // CHANGE
	static constexpr std::uint16_t TANK_ELEMENT = agiso::ddop::FIRST_OWN_ELEMENT;
	std::int32_t get_target_rate() const { return targetRate; }

private:
	void show(const agiso::Inputs &in);
	void show_number(std::uint16_t id, std::uint32_t value);

	Hal &hal;
	agiso::ImplementRuntime *runtime = nullptr;
	std::int32_t targetRate = 20000; // 0.01 l/ha, the unit of the TC
	float screenTimer_s = 0;
	std::string shownState;
	std::map<std::uint16_t, std::uint32_t> shownNumbers;
};
