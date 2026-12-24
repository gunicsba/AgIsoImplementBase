#include "machine.hpp"
#include "pool.hpp"

#include "agiso_implement/implement_runtime.hpp"
#include "isobus/isobus/isobus_standard_data_description_indices.hpp"

#include <cmath>

using namespace isobus;
using Element = task_controller_object::DeviceElementObject;
using ProcessData = task_controller_object::DeviceProcessDataObject;

namespace
{
	std::uint16_t ddi(DataDescriptionIndex index)
	{
		return static_cast<std::uint16_t>(index);
	}
}

// --- Mandatory -----------------------------------------------------------------------------------

agiso::Identity Machine::identity() const
{
	agiso::Identity id;
	id.manufacturerCode = 1407; // CHANGE: the code of the AgIsoStack++ examples, only for the bench
	id.identityNumber = 1; // CHANGE: different on every unit, e.g. from the MAC address
	id.deviceClass = 2; // CHANGE: tillage
	id.functionCode = static_cast<std::uint8_t>(NAME::Function::MachineControl); // CHANGE
	id.partNumber = "TEMPLATE-1"; // CHANGE: and everything below
	id.serialNumber = "1";
	id.manufacturerName = "Template";
	id.hardwareId = "TEMPLATE-HW-1";
	id.softwareVersion = "0.1.0";
	id.productCode = "TEMPLATE-1";
	id.productBrand = "Template";
	id.productModel = "Template machine";
	return id;
}

agiso::Capabilities Machine::capabilities() const
{
	agiso::Capabilities can;
	can.virtualTerminal = true;
	can.taskController = true;
	can.rateChannels = 1; // CHANGE: the rate of the tank
	return can;
}

void Machine::enter_safe_state(agiso::SafeReason)
{
	// CHANGE: every output of the machine. Write it straight to the hardware, do not wait for tick()
	for (std::size_t i = 0; i < SECTIONS; i++)
	{
		hal.set_section_valve(i, false);
	}
}

void Machine::tick(const agiso::Inputs &in)
{
	// CHANGE: your control. in.sections is all off unless the machine is operating
	for (std::size_t i = 0; i < SECTIONS; i++)
	{
		hal.set_section_valve(i, in.sections[i]);
	}

	screenTimer_s += in.elapsed_s;
	if (in.vtConnected && (screenTimer_s >= 0.2f)) // five times a second is enough for eyes, and spares the bus
	{
		screenTimer_s = 0;
		show(in);
	}
}

// --- The machine ---------------------------------------------------------------------------------

agiso::Geometry Machine::geometry() const
{
	// CHANGE: a mounted machine, 12 m wide, works 1.5 m behind the hitch
	agiso::Geometry g;
	g.connector = agiso::Connector::ThreePointMounted;
	g.boomX_mm = -1500;
	g.sections.assign(SECTIONS, agiso::Section{ 3000, 0 });
	g.sectionControl = true;
	g.turnOnTime_ms = 400;
	g.turnOffTime_ms = 200;
	g.workSwitch = true;
	return g;
}

bool Machine::read_work_switch()
{
	return hal.get_work_switch();
}

// --- Virtual Terminal ----------------------------------------------------------------------------

void Machine::on_start(agiso::ImplementRuntime &runtimeToUse)
{
	runtime = &runtimeToUse;
}

agiso::ObjectPool Machine::object_pool(const std::string &) const
{
	// CHANGE: one pool for each of languages(), if the machine has more than English
	return { pool::DATA, sizeof(pool::DATA), pool::VERSION };
}

void Machine::on_vt_connected()
{
	shownState.clear();
	shownNumbers.clear();
}

void Machine::on_vt_event(const agiso::VtEvent &event)
{
	if ((agiso::VtEvent::Type::SoftKey == event.type) && (agiso::VtEvent::Action::ButtonPressedOrLatched == event.action))
	{
		if (pool::CODE_START == event.key)
		{
			runtime->request_operation(true); // refused while there is a reason for the safe state
		}
		else if (pool::CODE_STOP == event.key)
		{
			runtime->request_operation(false);
		}
	}
}

void Machine::show(const agiso::Inputs &in)
{
	std::string state = !in.operating ? "OFF" : (in.inWorkPosition ? "WORKING" : "LIFTED");
	if (runtime->get_reason_active(agiso::SafeReason::StopAll))
	{
		state = "STOP BUTTON";
	}
	else if (runtime->get_reason_active(agiso::SafeReason::TractorLost))
	{
		state = "NO TRACTOR SPEED";
	}
	else if (agiso::SpeedSource::Simulated == in.speedSource)
	{
		state += " (SIMULATED)";
	}
	// Only what changed, and only remembered when it was sent
	if ((state != shownState) && runtime->get_vt()->send_change_string_value(pool::STR_STATE, state))
	{
		shownState = state;
	}
	show_number(pool::NUM_SPEED, static_cast<std::uint32_t>(std::lround(in.speed_kmh.value_or(0.0f) * 10.0f)));
	show_number(pool::NUM_AREA, static_cast<std::uint32_t>(runtime->get_area()));
}

void Machine::show_number(std::uint16_t id, std::uint32_t value)
{
	const auto shown = shownNumbers.find(id);
	if (((shownNumbers.end() == shown) || (shown->second != value)) && runtime->get_vt()->send_change_numeric_value(id, value))
	{
		shownNumbers[id] = value;
	}
}

// --- Task Controller -----------------------------------------------------------------------------

// The base describes the geometry, the sections, the work state and the area. Only the tank is ours.

bool Machine::extend_ddop(DeviceDescriptorObjectPool &pool, const std::string &) const
{
	enum : std::uint16_t
	{
		TANK = agiso::ddop::FIRST_OWN_OBJECT,
		TARGET_RATE,
		UNIT_RATE
	};
	return pool.add_device_element("Tank", TANK_ELEMENT, agiso::ddop::BOOM_OBJECT, Element::Type::Bin, TANK) &&
	  pool.add_device_process_data("Target rate", ddi(DataDescriptionIndex::SetpointVolumePerAreaApplicationRate), UNIT_RATE, static_cast<std::uint8_t>(ProcessData::PropertiesBit::MemberOfDefaultSet) | static_cast<std::uint8_t>(ProcessData::PropertiesBit::Settable), static_cast<std::uint8_t>(ProcessData::AvailableTriggerMethods::OnChange), TARGET_RATE) &&
	  pool.add_device_value_presentation("l/ha", 0, 0.01f, 0, UNIT_RATE) &&
	  agiso::ddop::add_child(pool, TANK, TARGET_RATE);
}

bool Machine::tc_read(std::uint16_t element, std::uint16_t index, std::int32_t &value)
{
	if ((TANK_ELEMENT == element) && (ddi(DataDescriptionIndex::SetpointVolumePerAreaApplicationRate) == index))
	{
		value = targetRate;
		return true;
	}
	return false;
}

bool Machine::tc_write(std::uint16_t element, std::uint16_t index, std::int32_t value)
{
	if ((TANK_ELEMENT == element) && (ddi(DataDescriptionIndex::SetpointVolumePerAreaApplicationRate) == index) && (value >= 0))
	{
		targetRate = value;
		return true;
	}
	return false;
}
