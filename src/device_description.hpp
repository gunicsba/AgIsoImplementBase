//================================================================================================
/// @file device_description.hpp
///
/// @brief Makes the device description (DDOP) of an implement from its Geometry.
//================================================================================================
#ifndef AGISO_IMPLEMENT_DEVICE_DESCRIPTION_HPP
#define AGISO_IMPLEMENT_DEVICE_DESCRIPTION_HPP

#include "agiso_implement/implement.hpp"

#include <memory>
#include <string>

namespace agiso
{
	/// @param[in] language One of Implement::languages(), for the texts
	/// @returns nullptr if an object could not be added, by the base or by Implement::extend_ddop()
	std::shared_ptr<isobus::DeviceDescriptorObjectPool> build_device_description(const Implement &implement, isobus::NAME name, const std::string &language);
}

#endif // AGISO_IMPLEMENT_DEVICE_DESCRIPTION_HPP
