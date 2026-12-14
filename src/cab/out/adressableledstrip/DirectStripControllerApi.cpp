#include "DirectStripControllerApi.h"
#include "../ftdichip/FTDI.h"
#include "../../../Log.h"
#include "../../../general/StringExtensions.h"
#include <algorithm>
#include <chrono>
#include <cstring>
#include <thread>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace DOF
{

class DirectStripTransport
{
public:
   virtual ~DirectStripTransport() {}

   virtual bool IsOpen() const = 0;
   virtual bool Write(const uint8_t* data, uint32_t length) = 0;
   virtual bool Read(uint8_t* data, uint32_t length, uint32_t& bytesRead) = 0;
   virtual void Close() = 0;
};

namespace
{

class LibftdiTransport : public DirectStripTransport
{
public:
   LibftdiTransport() {}
   virtual ~LibftdiTransport() { Close(); }

   FTDI* GetFtdi() { return &m_ftdi; }

   virtual bool IsOpen() const override { return m_ftdi.IsOpen(); }

   virtual bool Write(const uint8_t* data, uint32_t length) override
   {
      uint32_t dummy = 0;
      return m_ftdi.Write(data, length, dummy) == FTDI::FT_OK;
   }

   virtual bool Read(uint8_t* data, uint32_t length, uint32_t& bytesRead) override
   {
      bytesRead = 0;
      return m_ftdi.Read(data, length, bytesRead) == FTDI::FT_OK;
   }

   virtual void Close() override
   {
      if (m_ftdi.IsOpen())
         m_ftdi.Close();
   }

private:
   FTDI m_ftdi;
};

bool NameMatches(const std::vector<std::string>& nameBase, const std::string& description, int controllerNumber)
{
   for (const std::string& n : nameBase)
   {
      if (description == StringExtensions::Trim(n) + " " + std::to_string(controllerNumber))
         return true;
   }
   return false;
}

DirectStripTransport* OpenLibftdi(const std::vector<std::string>& nameBase, int controllerNumber, std::string& desc)
{
   LibftdiTransport* transport = new LibftdiTransport();
   FTDI* ftdi = transport->GetFtdi();

   FTDI::FT_STATUS ftStatus;

   uint32_t deviceCnt = 0;
   ftStatus = ftdi->GetNumberOfDevices(deviceCnt);

   if (ftStatus == FTDI::FT_OK && deviceCnt > 0)
   {
      std::vector<FTDI::FT_DEVICE_INFO_NODE> devices(deviceCnt);

      ftStatus = ftdi->GetDeviceInfoList(devices.data(), deviceCnt);
      if (ftStatus == FTDI::FT_OK)
      {
         for (uint32_t i = 0; i < deviceCnt; i++)
         {
            const FTDI::FT_DEVICE_INFO_NODE& di = devices[i];
            if (di.Type == FTDI::FT_DEVICE_232R && NameMatches(nameBase, di.Description, controllerNumber))
            {
               desc = di.Description;

               ftStatus = ftdi->OpenEx(di.Description, FTDI::FT_OPEN_BY_DESCRIPTION);
               if (ftStatus == FTDI::FT_OK)
               {
                  ftStatus = ftdi->Purge(0x01 + 0x02);
                  if (ftStatus == FTDI::FT_OK)
                     return transport;

                  Log::Exception(StringExtensions::Build("Purge failed for WS2811StripController {0}. Error: {1}", std::to_string(controllerNumber), std::to_string(ftStatus)));
               }
               else
               {
                  Log::Exception(StringExtensions::Build("Open failed for WS2811StripController {0}. Error: {1}", std::to_string(controllerNumber), std::to_string(ftStatus)));
               }
            }
         }
      }
      else
      {
         Log::Exception(StringExtensions::Build("Could not fetch devicelist for WS2811StripControllers. Error: {0}", std::to_string(ftStatus)));
      }
   }

   delete transport;
   return nullptr;
}

std::vector<std::string> ListLibftdiDescriptions()
{
   std::vector<std::string> descriptions;

   FTDI ftdi;
   uint32_t deviceCnt = 0;
   if (ftdi.GetNumberOfDevices(deviceCnt) == FTDI::FT_OK && deviceCnt > 0)
   {
      std::vector<FTDI::FT_DEVICE_INFO_NODE> devices(deviceCnt);
      if (ftdi.GetDeviceInfoList(devices.data(), deviceCnt) == FTDI::FT_OK)
      {
         for (uint32_t i = 0; i < deviceCnt; i++)
         {
            if (devices[i].Type == FTDI::FT_DEVICE_232R)
               descriptions.push_back(devices[i].Description);
         }
      }
   }

   return descriptions;
}

#ifdef _WIN32

class D2xxLibrary
{
public:
   struct DeviceInfoNode
   {
      uint32_t Flags;
      uint32_t Type;
      uint32_t ID;
      uint32_t LocId;
      char SerialNumber[16];
      char Description[64];
      void* ftHandle;
   };

   typedef uint32_t(__stdcall* CreateDeviceInfoListFn)(uint32_t*);
   typedef uint32_t(__stdcall* GetDeviceInfoListFn)(DeviceInfoNode*, uint32_t*);
   typedef uint32_t(__stdcall* OpenExFn)(void*, uint32_t, void**);
   typedef uint32_t(__stdcall* CloseFn)(void*);
   typedef uint32_t(__stdcall* ReadFn)(void*, void*, uint32_t, uint32_t*);
   typedef uint32_t(__stdcall* WriteFn)(void*, const void*, uint32_t, uint32_t*);
   typedef uint32_t(__stdcall* PurgeFn)(void*, uint32_t);
   typedef uint32_t(__stdcall* GetQueueStatusFn)(void*, uint32_t*);

   static const uint32_t FT_OK = 0;
   static const uint32_t FT_OPEN_BY_LOCATION = 4;
   static const uint32_t FT_DEVICE_232R = 5;

   CreateDeviceInfoListFn CreateDeviceInfoList;
   GetDeviceInfoListFn GetDeviceInfoList;
   OpenExFn OpenEx;
   CloseFn Close;
   ReadFn Read;
   WriteFn Write;
   PurgeFn Purge;
   GetQueueStatusFn GetQueueStatus;

   static D2xxLibrary* Get()
   {
      static D2xxLibrary library;
      return library.m_loaded ? &library : nullptr;
   }

private:
   HMODULE m_module;
   bool m_loaded;

   D2xxLibrary()
      : CreateDeviceInfoList(nullptr)
      , GetDeviceInfoList(nullptr)
      , OpenEx(nullptr)
      , Close(nullptr)
      , Read(nullptr)
      , Write(nullptr)
      , Purge(nullptr)
      , GetQueueStatus(nullptr)
      , m_module(nullptr)
      , m_loaded(false)
   {
      m_module = LoadLibraryA("ftd2xx.dll");
      if (!m_module)
         m_module = LoadLibraryA("ftd2xx64.dll");
      if (!m_module)
         return;

      CreateDeviceInfoList = reinterpret_cast<CreateDeviceInfoListFn>(reinterpret_cast<void*>(GetProcAddress(m_module, "FT_CreateDeviceInfoList")));
      GetDeviceInfoList = reinterpret_cast<GetDeviceInfoListFn>(reinterpret_cast<void*>(GetProcAddress(m_module, "FT_GetDeviceInfoList")));
      OpenEx = reinterpret_cast<OpenExFn>(reinterpret_cast<void*>(GetProcAddress(m_module, "FT_OpenEx")));
      Close = reinterpret_cast<CloseFn>(reinterpret_cast<void*>(GetProcAddress(m_module, "FT_Close")));
      Read = reinterpret_cast<ReadFn>(reinterpret_cast<void*>(GetProcAddress(m_module, "FT_Read")));
      Write = reinterpret_cast<WriteFn>(reinterpret_cast<void*>(GetProcAddress(m_module, "FT_Write")));
      Purge = reinterpret_cast<PurgeFn>(reinterpret_cast<void*>(GetProcAddress(m_module, "FT_Purge")));
      GetQueueStatus = reinterpret_cast<GetQueueStatusFn>(reinterpret_cast<void*>(GetProcAddress(m_module, "FT_GetQueueStatus")));

      m_loaded = CreateDeviceInfoList && GetDeviceInfoList && OpenEx && Close && Read && Write && Purge && GetQueueStatus;
   }
};

class D2xxTransport : public DirectStripTransport
{
public:
   D2xxTransport(D2xxLibrary* library)
      : m_library(library)
      , m_handle(nullptr)
   {
   }

   virtual ~D2xxTransport() { Close(); }

   bool OpenByLocation(uint32_t locId, uint32_t& status)
   {
      void* handle = nullptr;
      status = m_library->OpenEx(reinterpret_cast<void*>(static_cast<uintptr_t>(locId)), D2xxLibrary::FT_OPEN_BY_LOCATION, &handle);
      if (status != D2xxLibrary::FT_OK)
         return false;
      m_handle = handle;
      return true;
   }

   bool PurgeBuffers(uint32_t& status)
   {
      status = m_library->Purge(m_handle, 0x01 + 0x02);
      return status == D2xxLibrary::FT_OK;
   }

   virtual bool IsOpen() const override
   {
      if (!m_handle)
         return false;
      uint32_t dummy = 0;
      return m_library->GetQueueStatus(m_handle, &dummy) == D2xxLibrary::FT_OK;
   }

   virtual bool Write(const uint8_t* data, uint32_t length) override
   {
      if (!m_handle)
         return false;
      uint32_t dummy = 0;
      return m_library->Write(m_handle, data, length, &dummy) == D2xxLibrary::FT_OK;
   }

   virtual bool Read(uint8_t* data, uint32_t length, uint32_t& bytesRead) override
   {
      bytesRead = 0;
      if (!m_handle)
         return false;

      uint32_t available = 0;
      if (m_library->GetQueueStatus(m_handle, &available) != D2xxLibrary::FT_OK)
         return false;

      if (available == 0 || length == 0)
         return true;

      uint32_t toRead = (std::min)(available, length);
      return m_library->Read(m_handle, data, toRead, &bytesRead) == D2xxLibrary::FT_OK;
   }

   virtual void Close() override
   {
      if (m_handle)
      {
         m_library->Close(m_handle);
         m_handle = nullptr;
      }
   }

private:
   D2xxLibrary* m_library;
   void* m_handle;
};

DirectStripTransport* OpenD2xx(const std::vector<std::string>& nameBase, int controllerNumber, std::string& desc)
{
   D2xxLibrary* library = D2xxLibrary::Get();
   if (!library)
      return nullptr;

   uint32_t deviceCnt = 0;
   if (library->CreateDeviceInfoList(&deviceCnt) != D2xxLibrary::FT_OK || deviceCnt == 0)
      return nullptr;

   std::vector<D2xxLibrary::DeviceInfoNode> devices(deviceCnt);
   uint32_t ftStatus = library->GetDeviceInfoList(devices.data(), &deviceCnt);
   if (ftStatus != D2xxLibrary::FT_OK)
   {
      Log::Exception(StringExtensions::Build("Could not fetch devicelist for WS2811StripControllers. Error: {0}", std::to_string(ftStatus)));
      return nullptr;
   }

   for (uint32_t i = 0; i < deviceCnt; i++)
   {
      const D2xxLibrary::DeviceInfoNode& di = devices[i];
      std::string description(di.Description, strnlen(di.Description, sizeof(di.Description)));

      if (di.Type == D2xxLibrary::FT_DEVICE_232R && NameMatches(nameBase, description, controllerNumber))
      {
         desc = description;

         D2xxTransport* transport = new D2xxTransport(library);
         if (transport->OpenByLocation(di.LocId, ftStatus))
         {
            if (transport->PurgeBuffers(ftStatus))
               return transport;

            Log::Exception(StringExtensions::Build("Purge failed for WS2811StripController {0}. Error: {1}", std::to_string(controllerNumber), std::to_string(ftStatus)));
         }
         else
         {
            Log::Exception(StringExtensions::Build("Open failed for WS2811StripController {0}. Error: {1}", std::to_string(controllerNumber), std::to_string(ftStatus)));
         }
         delete transport;
      }
   }

   return nullptr;
}

std::vector<std::string> ListD2xxDescriptions()
{
   std::vector<std::string> descriptions;

   D2xxLibrary* library = D2xxLibrary::Get();
   if (!library)
      return descriptions;

   uint32_t deviceCnt = 0;
   if (library->CreateDeviceInfoList(&deviceCnt) != D2xxLibrary::FT_OK || deviceCnt == 0)
      return descriptions;

   std::vector<D2xxLibrary::DeviceInfoNode> devices(deviceCnt);
   if (library->GetDeviceInfoList(devices.data(), &deviceCnt) != D2xxLibrary::FT_OK)
      return descriptions;

   for (uint32_t i = 0; i < deviceCnt; i++)
   {
      if (devices[i].Type == D2xxLibrary::FT_DEVICE_232R)
         descriptions.push_back(std::string(devices[i].Description, strnlen(devices[i].Description, sizeof(devices[i].Description))));
   }

   return descriptions;
}

#endif

}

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
      if (!m_ft245r->Write(cmd, 1))
         Close();
   }
}

void DirectStripControllerApi::DisplayData(int length)
{
   std::lock_guard<std::recursive_mutex> lock(m_ft245rLocker);

   if (m_ft245r != nullptr)
   {
      uint8_t cmd[] = { 'O', static_cast<uint8_t>(length / 256), static_cast<uint8_t>(length & 255) };
      if (!m_ft245r->Write(cmd, 3))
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
      if (!m_ft245r->Write(header, 3) || !m_ft245r->Write(data.data(), static_cast<uint32_t>(data.size())))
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
      if (!m_ft245r->Write(header, 3))
      {
         Close();
         return data;
      }

      uint32_t total = 0;
      auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
      while (total < static_cast<uint32_t>(length) && std::chrono::steady_clock::now() < deadline)
      {
         uint32_t bytesRead = 0;
         if (!m_ft245r->Read(data.data() + total, static_cast<uint32_t>(length) - total, bytesRead))
         {
            Close();
            break;
         }
         total += bytesRead;
         if (bytesRead == 0)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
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
      if (!m_ft245r->Write(header, 3) || !m_ft245r->Write(data.data(), static_cast<uint32_t>(data.size())))
         Close();
   }
}

bool DirectStripControllerApi::GetDeviceIsPresent() const { return m_ft245r != nullptr && m_ft245r->IsOpen(); }

void DirectStripControllerApi::Open(int controllerNumber)
{
   std::lock_guard<std::recursive_mutex> lock(m_ft245rLocker);

   Close();

   std::string desc = "";
   m_controllerNumber = controllerNumber;

#ifdef _WIN32
   m_ft245r = OpenD2xx(s_controllerNameBase, controllerNumber, desc);
#endif
   if (m_ft245r == nullptr)
   {
      std::string libftdiDesc = "";
      m_ft245r = OpenLibftdi(s_controllerNameBase, controllerNumber, libftdiDesc);
      if (desc.empty())
         desc = libftdiDesc;
   }

   if (m_ft245r == nullptr)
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

   if (!m_ft245r->Read(response, sizeof(response), bytesRead) || bytesRead == 0)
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

      uint8_t zeros[10] = { 0 };
      for (int i = 0; i < 2000; i++)
      {
         m_ft245r->Write(zeros, 10);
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
      m_ft245r->Close();
      delete m_ft245r;
      m_ft245r = nullptr;
   }
}

std::vector<int> DirectStripControllerApi::GetAvailableControllerNumbers()
{
   std::vector<int> l;

   std::vector<std::string> descriptions;
#ifdef _WIN32
   descriptions = ListD2xxDescriptions();
#endif
   std::vector<std::string> libftdiDescriptions = ListLibftdiDescriptions();
   descriptions.insert(descriptions.end(), libftdiDescriptions.begin(), libftdiDescriptions.end());

   for (const std::string& description : descriptions)
   {
      for (const std::string& n : s_controllerNameBase)
      {
         std::string prefix = StringExtensions::Trim(n) + " ";
         if (description.compare(0, prefix.size(), prefix) == 0)
         {
            int controllerNr = 0;
            try
            {
               controllerNr = std::stoi(description.substr(n.size()));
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
   return l;
}

}
