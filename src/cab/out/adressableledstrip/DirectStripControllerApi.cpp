#include "DirectStripControllerApi.h"
#include "../../../Log.h"
#include "../../../general/StringExtensions.h"
#include <algorithm>
#include <chrono>
#include <thread>

namespace DOF
{

const std::vector<std::string> DirectStripControllerApi::s_controllerNameBase = { "WS2811 Strip Controller", "Direct Strip Controller" };

DirectStripControllerApi::DirectStripControllerApi()
   : m_controllerNumber(0)
   , m_errorCorrectionCnt(0)
   , m_ft245r(nullptr)
{
}

DirectStripControllerApi::DirectStripControllerApi(int controllerNumber)
   : m_controllerNumber(0)
   , m_errorCorrectionCnt(0)
   , m_ft245r(nullptr)
{
   Open(controllerNumber);
}

DirectStripControllerApi::~DirectStripControllerApi() { Close(); }

void DirectStripControllerApi::ClearData()
{
   std::lock_guard<std::recursive_mutex> lock(m_ft245rLocker);

   if (m_ft245r != nullptr)
   {
      uint8_t cmd[] = { 'C' };
      uint32_t dummy = 0;
      if (m_ft245r->Write(cmd, 1, dummy) != FTDI::FT_OK)
         Close();
   }
}

void DirectStripControllerApi::DisplayData(int length)
{
   std::lock_guard<std::recursive_mutex> lock(m_ft245rLocker);

   if (m_ft245r != nullptr)
   {
      uint8_t cmd[] = { 'O', static_cast<uint8_t>(length / 256), static_cast<uint8_t>(length & 255) };
      uint32_t dummy = 0;
      if (m_ft245r->Write(cmd, 3, dummy) != FTDI::FT_OK)
         Close();
      else
         FT245RCharReceived();
   }
}

void DirectStripControllerApi::SetAndDisplayData(const std::vector<uint8_t>& data)
{
   std::lock_guard<std::recursive_mutex> lock(m_ft245rLocker);

   SetData(data);
   DisplayData(static_cast<int>(data.size()));
}

void DirectStripControllerApi::SetData(const std::vector<uint8_t>& data)
{
   uint8_t header[] = { 'R', static_cast<uint8_t>(data.size() / 256), static_cast<uint8_t>(data.size() & 255) };

   std::lock_guard<std::recursive_mutex> lock(m_ft245rLocker);

   if (m_ft245r != nullptr)
   {
      uint32_t dummy = 0;
      if (m_ft245r->Write(header, 3, dummy) != FTDI::FT_OK || m_ft245r->Write(data.data(), static_cast<uint32_t>(data.size()), dummy) != FTDI::FT_OK)
         Close();
   }
}

std::vector<uint8_t> DirectStripControllerApi::ReadData(int length)
{
   std::vector<uint8_t> data(length);
   uint8_t header[] = { 'S', static_cast<uint8_t>(length / 256), static_cast<uint8_t>(length & 255) };

   std::lock_guard<std::recursive_mutex> lock(m_ft245rLocker);

   if (m_ft245r != nullptr)
   {
      uint32_t dummy = 0;
      if (m_ft245r->Write(header, 3, dummy) != FTDI::FT_OK)
      {
         Close();
         return data;
      }

      uint32_t total = 0;
      auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
      while (total < static_cast<uint32_t>(length) && std::chrono::steady_clock::now() < deadline)
      {
         uint32_t bytesRead = 0;
         if (m_ft245r->Read(data.data() + total, static_cast<uint32_t>(length) - total, bytesRead) != FTDI::FT_OK)
         {
            Close();
            break;
         }
         total += bytesRead;
      }
   }

   return data;
}

void DirectStripControllerApi::SetAndDisplayPackedData(const std::vector<uint8_t>& data)
{
   std::lock_guard<std::recursive_mutex> lock(m_ft245rLocker);

   SetPackedData(data);
   DisplayData(static_cast<int>(data.size()));
}

void DirectStripControllerApi::SetPackedData(const std::vector<uint8_t>& data)
{
   int dataPos = 0;

   int dataLength = static_cast<int>(data.size());
   if (dataLength % 3 != 0)
      dataLength -= (dataLength % 3);

   std::vector<uint8_t> packed(static_cast<size_t>(dataLength + (dataLength / 127) + 8));
   int packedPos = 3;

   int blockStartPos = 0;
   uint8_t blockSize = 0;

   while (dataPos < dataLength)
   {
      blockStartPos = packedPos++;
      packed[packedPos++] = data[dataPos++];
      packed[packedPos++] = data[dataPos++];
      packed[packedPos++] = data[dataPos++];
      blockSize = 1;

      if (dataPos >= dataLength)
      {
         packed[blockStartPos] = blockSize;
      }
      else
      {
         if (packed[blockStartPos + 1] != data[dataPos] || packed[blockStartPos + 2] != data[dataPos + 1] || packed[blockStartPos + 3] != data[dataPos + 2])
         {
            while (blockSize < 127 && dataPos < dataLength && ((dataPos >= dataLength - 3) || (data[dataPos] != data[dataPos + 3] || data[dataPos + 1] != data[dataPos + 4] || data[dataPos + 2] != data[dataPos + 5])))
            {
               packed[packedPos++] = data[dataPos++];
               packed[packedPos++] = data[dataPos++];
               packed[packedPos++] = data[dataPos++];
               blockSize++;
            }
            packed[blockStartPos] = blockSize;
         }
         else
         {
            while (blockSize < 127 && dataPos < dataLength && packed[blockStartPos + 1] == data[dataPos] && packed[blockStartPos + 2] == data[dataPos + 1] && packed[blockStartPos + 3] == data[dataPos + 2])
            {
               dataPos += 3;
               blockSize++;
            }
            packed[blockStartPos] = static_cast<uint8_t>(blockSize + 128);
         }
      }
   }

   packed[packedPos++] = 0;

   uint8_t header[] = { 'P', static_cast<uint8_t>(packedPos / 256), static_cast<uint8_t>(packedPos & 255) };

   std::lock_guard<std::recursive_mutex> lock(m_ft245rLocker);

   if (m_ft245r != nullptr)
   {
      uint32_t dummy = 0;
      if (m_ft245r->Write(header, 3, dummy) != FTDI::FT_OK || m_ft245r->Write(data.data(), static_cast<uint32_t>(data.size()), dummy) != FTDI::FT_OK)
         Close();
   }
}

bool DirectStripControllerApi::GetDeviceIsPresent() const { return m_ft245r != nullptr && m_ft245r->IsOpen(); }

void DirectStripControllerApi::Open(int controllerNumber)
{
   std::lock_guard<std::recursive_mutex> lock(m_ft245rLocker);

   Close();

   bool ok = false;

   std::string desc = "";
   m_controllerNumber = controllerNumber;

   m_ft245r = new FTDI();
   FTDI::FT_STATUS ftStatus;

   uint32_t deviceCnt = 0;
   ftStatus = m_ft245r->GetNumberOfDevices(deviceCnt);

   if (ftStatus == FTDI::FT_OK && deviceCnt > 0)
   {
      std::vector<FTDI::FT_DEVICE_INFO_NODE> devices(deviceCnt);

      ftStatus = m_ft245r->GetDeviceInfoList(devices.data(), deviceCnt);
      if (ftStatus == FTDI::FT_OK)
      {
         for (uint32_t i = 0; i < deviceCnt; i++)
         {
            const FTDI::FT_DEVICE_INFO_NODE& di = devices[i];
            if (di.Type == FTDI::FT_DEVICE_232R)
            {
               bool nameMatch = false;
               for (const std::string& n : s_controllerNameBase)
               {
                  if (di.Description == StringExtensions::Trim(n) + " " + std::to_string(controllerNumber))
                  {
                     nameMatch = true;
                     break;
                  }
               }

               if (nameMatch)
               {
                  desc = di.Description;

                  ftStatus = m_ft245r->OpenEx(di.Description, FTDI::FT_OPEN_BY_DESCRIPTION);
                  if (ftStatus == FTDI::FT_OK)
                  {
                     ftStatus = m_ft245r->Purge(0x01 + 0x02);
                     if (ftStatus == FTDI::FT_OK)
                     {
                        ok = true;
                        break;
                     }
                     else
                     {
                        Log::Exception(StringExtensions::Build("Purge failed for WS2811StripController {0}. Error: {1}", std::to_string(controllerNumber), std::to_string(ftStatus)));
                     }
                  }
                  else
                  {
                     Log::Exception(StringExtensions::Build("Open failed for WS2811StripController {0}. Error: {1}", std::to_string(controllerNumber), std::to_string(ftStatus)));
                  }
               }
            }
         }
      }
      else
      {
         Log::Exception(StringExtensions::Build("Could not fetch devicelist for WS2811StripControllers. Error: {0}", std::to_string(ftStatus)));
      }
   }

   if (!ok)
   {
      if (!StringExtensions::IsNullOrWhiteSpace(desc))
         Log::Warning(StringExtensions::Build("{0} detected, but could not open connection.", desc));
      else
         Log::Warning(StringExtensions::Build("Direct Strip Controller with number {0} not found.", std::to_string(controllerNumber)));
      Close();
   }
   else
   {
      Log::Write(StringExtensions::Build("{0} detected and connection opend.", desc));
   }
}

void DirectStripControllerApi::FT245RCharReceived()
{
   uint8_t response[256];
   uint32_t bytesRead = 0;

   if (m_ft245r->Read(response, sizeof(response), bytesRead) != FTDI::FT_OK || bytesRead == 0)
      return;

   bool ok = true;
   for (uint32_t i = 0; i < bytesRead; i++)
   {
      if (response[i] == 0x4e)
      {
         ok = false;
         break;
      }
   }

   if (!ok)
   {
      m_errorCorrectionCnt++;
      if (m_errorCorrectionCnt <= 30)
      {
         Log::Warning(StringExtensions::Build("Received unexpected answer from Direct Strip Controller with number {0}. Will try to fix problem.", std::to_string(m_controllerNumber)));
         if (m_errorCorrectionCnt == 30)
            Log::Write("No further warnings will be recorded for unexpected answers from this unit.");
      }

      uint32_t dummy = 0;
      uint8_t zeros[10] = { 0 };
      for (int i = 0; i < 2000; i++)
      {
         m_ft245r->Write(zeros, 10, dummy);
         std::this_thread::sleep_for(std::chrono::milliseconds(10));
         bytesRead = 0;
         m_ft245r->Read(response, sizeof(response), bytesRead);
         if (bytesRead > 0)
         {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            m_ft245r->Read(response, sizeof(response), bytesRead);
            break;
         }
      }
   }
}

void DirectStripControllerApi::Close()
{
   std::lock_guard<std::recursive_mutex> lock(m_ft245rLocker);

   if (m_ft245r != nullptr)
   {
      if (m_ft245r->IsOpen())
         m_ft245r->Close();

      delete m_ft245r;
      m_ft245r = nullptr;
   }
}

std::vector<int> DirectStripControllerApi::GetAvailableControllerNumbers()
{
   std::vector<int> l;

   FTDI ftd2xxWrapper;
   FTDI::FT_STATUS ftStatus;

   uint32_t deviceCnt = 0;
   ftStatus = ftd2xxWrapper.GetNumberOfDevices(deviceCnt);

   if (ftStatus == FTDI::FT_OK && deviceCnt > 0)
   {
      std::vector<FTDI::FT_DEVICE_INFO_NODE> devices(deviceCnt);

      ftStatus = ftd2xxWrapper.GetDeviceInfoList(devices.data(), deviceCnt);
      if (ftStatus == FTDI::FT_OK)
      {
         for (uint32_t i = 0; i < deviceCnt; i++)
         {
            const FTDI::FT_DEVICE_INFO_NODE& di = devices[i];
            if (di.Type == FTDI::FT_DEVICE_232R)
            {
               for (const std::string& n : s_controllerNameBase)
               {
                  std::string prefix = StringExtensions::Trim(n) + " ";
                  if (di.Description.compare(0, prefix.size(), prefix) == 0)
                  {
                     int controllerNr = 0;
                     try
                     {
                        controllerNr = std::stoi(di.Description.substr(n.size()));
                     }
                     catch (...)
                     {
                        break;
                     }
                     if (controllerNr > 0)
                        l.push_back(controllerNr);
                     break;
                  }
               }
            }
         }
      }
   }
   return l;
}

}
