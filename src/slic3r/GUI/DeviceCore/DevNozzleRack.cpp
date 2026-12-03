#include "DevNozzleRack.h"
#include "DevUtil.h"
#include "DevFilaSystem.h"
#include "DevFilaSystem.h" // H3C_DATA_LAYER
#include "slic3r/GUI/DeviceManager.hpp"

#include <cstdint>
#include <wx/event.h>
#include "slic3r/GUI/DeviceCore/DevNozzleSystem.h"
#include "slic3r/GUI/DeviceCore/DevFirmware.h"
#include "slic3r/GUI/DeviceManager.hpp"
#include <boost/log/trivial.hpp>
#include <nlohmann/json.hpp>

wxDEFINE_EVENT(DEV_RACK_EVENT_READING_FINISHED, wxCommandEvent);
namespace Slic3r
{

DevNozzleRack::DevNozzleRack(DevNozzleSystem* nozzle_system)
    : wxEvtHandler(), m_nozzle_system(nozzle_system)
{

}


void DevNozzleRack::Reset()
{
    m_position = RACK_POS_UNKNOWN;
    m_status = RACK_STATUS_UNKNOWN;
    m_rack_type = RackType::None;
    m_rack_cali_detail_bits = 0;
    m_rack_type = -1;
    m_rack_nozzles.clear();
}

bool DevNozzleRack::IsHotendDockingCalibrated(int addr_id) const
{
    if (addr_id < 0) {
        return false;
    }
    return DevUtil::get_flag_bits(m_rack_cali_detail_bits, 5 + addr_id, 1) == 1;
}

bool DevNozzleRack::HasHotendSlotDockingCalibrated() const
{
    const int slot_count = GetTotalRackNozzleCount();
    for (int addr_id = 0; addr_id < slot_count; ++addr_id) {
        if (IsHotendDockingCalibrated(addr_id)) {
            return true;
        }
    }
    return false;
}

void DevNozzleRack::SendReadingFinished()
{
   wxCommandEvent evt(DEV_RACK_EVENT_READING_FINISHED);
   evt.SetEventObject(this);
   wxPostEvent(this, evt);
}

bool DevNozzleRack::IsDirectConnectedRack() const
{
    // Direct-connected racks report a positive type in "info2". Type AB (0) is the H2C-style rack,
    // and a report without "info2" (type -1) is not a direct-connected rack.
    return m_rack_type > 0;
    // Bambu Studio reads the rack type from the rack's "info2" field. Orca does not parse it yet,
    // so recognise the one such printer by model.
    const MachineObject* owner = m_nozzle_system ? m_nozzle_system->GetOwner() : nullptr;
    return owner && owner->printer_type == "N11";
    if (m_rack_type >= 0)
        return m_rack_type > 0; // Type AB is zero. Direct-connected racks have a positive type.
    // Older reports omit the rack type. The H3C uses a direct-connected rack.
    const MachineObject* owner = m_nozzle_system ? m_nozzle_system->GetOwner() : nullptr;
    return owner && owner->printer_type == "N10";
}

DevNozzle DevNozzleRack::GetNozzle(int idx) const
{
    auto iter = m_rack_nozzles.find(idx);
    if (iter == m_rack_nozzles.end()) {
        DevNozzle nozzle;
        nozzle.SetOnRack(true);
        return nozzle;
    }

    return iter->second;
}

DevFirmwareVersionInfo DevNozzleRack::GetNozzleFirmwareInfo(int nozzle_id) const
{
    auto iter = m_rack_nozzles_firmware.find(nozzle_id);
    return iter != m_rack_nozzles_firmware.end() ? iter->second : DevFirmwareVersionInfo();
}


bool DevNozzleRack::HasUnreliableNozzles() const
{
    for (const auto& nozzle : m_rack_nozzles)
    {
        if (!nozzle.second.IsInfoReliable())
        {
            return true;
        }
    }
    return false;
}

bool DevNozzleRack::HasUnknownNozzles() const
{
    for (const auto& nozzle : m_rack_nozzles)
    {
        if (nozzle.second.IsUnknown())
        {
            return true;
        }
    }
    return false;
}

int DevNozzleRack::GetKnownNozzleCount() const
{
    int count = 0;
    for (const auto& nozzle : m_rack_nozzles)
    {
        if (!nozzle.second.IsEmpty() && !nozzle.second.IsUnknown())
        {
            count++;
        }
    }

    return count;
}

void DevNozzleRack::ParseRackInfo(const nlohmann::json& rack_info)
{
    ParseRackInfoV1_0(rack_info);
}

void DevNozzleRack::ParseRackInfoV1_0(const nlohmann::json& rack_info)
{
    const auto info2 = rack_info.find("info2");
    if (info2 != rack_info.end() && info2->is_number_integer() && *info2 >= 0)
        m_rack_type = DevUtil::get_flag_bits(info2->get<std::uint64_t>(), 1, 4);

    DevJsonValParser::ParseVal(rack_info, "stat", m_status, RACK_STATUS_UNKNOWN);
    if (m_status < RACK_STATUS_UNKNOWN || m_status >= RACK_STATUS_END)
    {
        m_status = RACK_STATUS_UNKNOWN; // Reset to default if out of range
        BOOST_LOG_TRIVIAL(error) << __FUNCTION__ << ": Invalid rack status: " << m_status << ", reset";
    }

    // H3C_DATA_LAYER: rack type (Bambu Studio DevNozzleRack.cpp ParseRackInfoV1_0)
    if (rack_info.contains("info")) {
        m_rack_type = RackType_AB;
    }
    if (rack_info.contains("info2") && rack_info["info2"].is_number_integer()) {
        const int info2 = rack_info["info2"].get<int>();
        m_rack_type = (RackType) DevUtil::get_flag_bits(info2, 1, 4);
    }

    DevJsonValParser::ParseVal(rack_info, "pos", m_position, RACK_POS_UNKNOWN);
    if (m_position < RACK_POS_UNKNOWN || m_position >= RACK_POS_END)
    {
        m_position = RACK_POS_UNKNOWN; // Reset to default if out of range
        BOOST_LOG_TRIVIAL(error) << __FUNCTION__ << ": Invalid rack position: " << m_position << ", reset";
    }

    if (rack_info.contains("info2") && rack_info["info2"].is_number_integer()) {
        m_cali_status = (RackCaliStatus) DevUtil::get_flag_bits(rack_info["info2"].get<int>(), 0, 1);
        // Orca: kept whole for the per-position docking-calibration bits (bit 5 + addr_id)
        m_rack_cali_detail_bits = rack_info["info2"].get<int>();
    } else {
        DevJsonValParser::ParseVal(rack_info, "info", m_cali_status);
    }
}

int DevNozzleRack::GetTotalRackNozzleCount() const
{
    if (m_rack_type == RackType_AB) {
        return 6;
    } else if (IsDirectConnectedRack()) {
        MachineObject* obj = m_nozzle_system ? m_nozzle_system->GetOwner() : nullptr;
        int vt_count = obj ? (int) obj->vt_slot.size() : 0;
        return vt_count > 0 ? vt_count : 9;
    }
    return 0;
}

};
