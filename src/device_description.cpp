//================================================================================================
/// @file device_description.cpp
///
/// @brief Makes the device description (DDOP) of an implement from its Geometry.
//================================================================================================
#include "device_description.hpp"

#include "isobus/isobus/can_constants.hpp"
#include "isobus/isobus/isobus_standard_data_description_indices.hpp"

#include <cstdio>

using namespace isobus;

namespace agiso
{
	namespace
	{
		using Element = task_controller_object::DeviceElementObject;
		using ProcessData = task_controller_object::DeviceProcessDataObject;

		constexpr std::uint8_t DEFAULT_SET = static_cast<std::uint8_t>(ProcessData::PropertiesBit::MemberOfDefaultSet);
		constexpr std::uint8_t SETTABLE = static_cast<std::uint8_t>(ProcessData::PropertiesBit::Settable);
		constexpr std::uint8_t ON_CHANGE = static_cast<std::uint8_t>(ProcessData::AvailableTriggerMethods::OnChange);
		constexpr std::uint8_t TOTAL = static_cast<std::uint8_t>(ProcessData::AvailableTriggerMethods::Total);

		// Object ids below ddop::DEVICE_OBJECT, used for the units
		constexpr std::uint16_t UNIT_MM = 10, UNIT_M = 11, UNIT_HA = 12, UNIT_MS = 13;

		bool build(DeviceDescriptorObjectPool &pool, const Implement &implement, NAME name, const std::string &label, const std::string &language)
		{
			const Identity identity = implement.identity();
			const Geometry geometry = implement.geometry();
			std::uint16_t nextId = ddop::BOOM_OBJECT + 1;
			bool ok = true;

			auto tr = [&](const char *text) { return implement.translate(text, language); };
			auto process = [&](std::uint16_t parent, const std::string &text, DataDescriptionIndex ddi, std::uint16_t unit, std::uint8_t properties, std::uint8_t triggers) {
				ok = ok && pool.add_device_process_data(text, static_cast<std::uint16_t>(ddi), unit, properties, triggers, nextId) && ddop::add_child(pool, parent, nextId);
				nextId++;
			};
			auto property = [&](std::uint16_t parent, const std::string &text, DataDescriptionIndex ddi, std::int32_t value, std::uint16_t unit) {
				ok = ok && pool.add_device_property(text, value, static_cast<std::uint16_t>(ddi), unit, nextId) && ddop::add_child(pool, parent, nextId);
				nextId++;
			};

			ok = ok && pool.add_device(identity.productModel, identity.softwareVersion, identity.serialNumber, label, { static_cast<std::uint8_t>(language[0]), static_cast<std::uint8_t>(language[1]), 0x50, 0x00, 0x55, 0x55, 0xFF }, {}, name.get_full_name());
			ok = ok && pool.add_device_element(tr("Device"), ddop::DEVICE_ELEMENT, 0, Element::Type::Device, ddop::DEVICE_OBJECT);
			process(ddop::DEVICE_OBJECT, tr("Work state"), DataDescriptionIndex::ActualWorkState, NULL_OBJECT_ID, DEFAULT_SET, ON_CHANGE);
			process(ddop::DEVICE_OBJECT, tr("Default data"), DataDescriptionIndex::RequestDefaultProcessData, NULL_OBJECT_ID, 0, TOTAL);

			ok = ok && pool.add_device_element(tr("Connector"), ddop::CONNECTOR_ELEMENT, ddop::DEVICE_OBJECT, Element::Type::Connector, ddop::CONNECTOR_OBJECT);
			property(ddop::CONNECTOR_OBJECT, "X", DataDescriptionIndex::DeviceElementOffsetX, geometry.connectorX_mm, UNIT_MM);
			property(ddop::CONNECTOR_OBJECT, "Y", DataDescriptionIndex::DeviceElementOffsetY, 0, UNIT_MM);
			property(ddop::CONNECTOR_OBJECT, tr("Type"), DataDescriptionIndex::ConnectorType, static_cast<std::int32_t>(geometry.connector), NULL_OBJECT_ID);
			if (geometry.pivotX_mm.has_value())
			{
				property(ddop::CONNECTOR_OBJECT, tr("Pivot X"), DataDescriptionIndex::ConnectorPivotXOffset, geometry.pivotX_mm.value(), UNIT_MM);
			}

			ok = ok && pool.add_device_element(tr("Boom"), ddop::BOOM_ELEMENT, ddop::DEVICE_OBJECT, Element::Type::Function, ddop::BOOM_OBJECT);
			property(ddop::BOOM_OBJECT, "X", DataDescriptionIndex::DeviceElementOffsetX, geometry.boomX_mm, UNIT_MM);
			property(ddop::BOOM_OBJECT, "Y", DataDescriptionIndex::DeviceElementOffsetY, geometry.boomY_mm, UNIT_MM);
			process(ddop::BOOM_OBJECT, tr("Working width"), DataDescriptionIndex::ActualWorkingWidth, UNIT_M, DEFAULT_SET, ON_CHANGE);
			process(ddop::BOOM_OBJECT, tr("Area"), DataDescriptionIndex::TotalArea, UNIT_HA, DEFAULT_SET | SETTABLE, TOTAL);
			if (geometry.sectionControl)
			{
				process(ddop::BOOM_OBJECT, tr("Section control"), DataDescriptionIndex::SectionControlState, NULL_OBJECT_ID, DEFAULT_SET | SETTABLE, ON_CHANGE);
				property(ddop::BOOM_OBJECT, tr("Turn on time"), DataDescriptionIndex::SCSetpointTurnOnTime, geometry.turnOnTime_ms, UNIT_MS);
				property(ddop::BOOM_OBJECT, tr("Turn off time"), DataDescriptionIndex::SCSetpointTurnOffTime, geometry.turnOffTime_ms, UNIT_MS);
			}
			for (std::size_t first = 0; first < geometry.sections.size(); first += 16)
			{
				const std::string range = std::to_string(first + 1) + "-" + std::to_string(first + 16);
				const auto group = static_cast<std::uint16_t>(first / 16);
				process(ddop::BOOM_OBJECT, tr("Sections") + " " + range, static_cast<DataDescriptionIndex>(static_cast<std::uint16_t>(DataDescriptionIndex::ActualCondensedWorkState1_16) + group), NULL_OBJECT_ID, DEFAULT_SET, ON_CHANGE);
				if (geometry.sectionControl)
				{
					process(ddop::BOOM_OBJECT, tr("Set sections") + " " + range, static_cast<DataDescriptionIndex>(static_cast<std::uint16_t>(DataDescriptionIndex::SetpointCondensedWorkState1_16) + group), NULL_OBJECT_ID, DEFAULT_SET | SETTABLE, ON_CHANGE);
				}
			}

			std::int32_t left = geometry.boomY_mm - geometry.width_mm() / 2; // Y points to the right
			for (std::size_t i = 0; i < geometry.sections.size(); i++)
			{
				const Section &section = geometry.sections[i];
				const std::uint16_t object = nextId++;
				ok = ok && pool.add_device_element(tr("Section") + " " + std::to_string(i + 1), static_cast<std::uint16_t>(ddop::FIRST_SECTION_ELEMENT + i), ddop::BOOM_OBJECT, Element::Type::Section, object);
				property(object, "X", DataDescriptionIndex::DeviceElementOffsetX, geometry.boomX_mm + section.offsetX_mm, UNIT_MM);
				property(object, "Y", DataDescriptionIndex::DeviceElementOffsetY, left + section.width_mm / 2, UNIT_MM);
				property(object, tr("Width"), DataDescriptionIndex::ActualWorkingWidth, section.width_mm, UNIT_M);
				left += section.width_mm;
			}
			ok = ok && pool.add_device_value_presentation("mm", 0, 1.0f, 0, UNIT_MM);
			ok = ok && pool.add_device_value_presentation("m", 0, 0.001f, 2, UNIT_M);
			ok = ok && pool.add_device_value_presentation("ha", 0, 0.0001f, 2, UNIT_HA);
			ok = ok && (!geometry.sectionControl || pool.add_device_value_presentation("ms", 0, 1.0f, 0, UNIT_MS));
			return ok && implement.extend_ddop(pool, language);
		}
	}

	bool ddop::add_child(DeviceDescriptorObjectPool &pool, std::uint16_t parentObject, std::uint16_t childObject)
	{
		const auto parent = pool.get_object_by_id(parentObject);
		if ((nullptr == parent) || (task_controller_object::ObjectTypes::DeviceElement != parent->get_object_type()))
		{
			return false;
		}
		std::static_pointer_cast<Element>(parent)->add_reference_to_child_object(childObject);
		return true;
	}

	std::shared_ptr<DeviceDescriptorObjectPool> build_device_description(const Implement &implement, NAME name, const std::string &language)
	{
		// The TC keeps a description by its structure label. The label is made from the contents, so no change
		// of the geometry, of the units or of the machine's own values can be forgotten.
		DeviceDescriptorObjectPool draft;
		std::vector<std::uint8_t> binary;
		if (!build(draft, implement, name, "0000000", language) || !draft.generate_binary_object_pool(binary))
		{
			return nullptr;
		}
		std::uint32_t hash = 2166136261U; // FNV-1a
		for (std::uint8_t byte : binary)
		{
			hash = (hash ^ byte) * 16777619U;
		}
		char label[8];
		std::snprintf(label, sizeof(label), "%07X", static_cast<unsigned int>(hash & 0xFFFFFFF));

		auto pool = std::make_shared<DeviceDescriptorObjectPool>();
		return build(*pool, implement, name, label, language) ? pool : nullptr;
	}
}
