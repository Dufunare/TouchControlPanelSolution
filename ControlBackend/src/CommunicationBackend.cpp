#include "pch.h"
// Must precede Windows.h (including indirect project precompiled includes).
#include <winsock2.h>
#include <ws2tcpip.h>
#include "CommunicationBackend.h"
#include "RelayV2Frame.h"
#include "ServoPWorkspace.h"
#include "BoundedSocketWrite.h"

#include <atomic>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace touchpanel
{
    namespace
    {
        constexpr std::uint16_t kTransitDefaultPort = 8888;
        constexpr std::uint16_t kRobotControlPort = 29999;
        constexpr std::uint16_t kRobotMotionPort = 30003;

        constexpr double kMotionXMin = -350.0;
        constexpr double kMotionXMax = 650.0;
        constexpr double kMotionYMin = -350.0;
        constexpr double kMotionYMax = 350.0;
        constexpr double kMotionZMin = 50.0;
        constexpr double kMotionZMax = 500.0;

        std::string trimCr(std::string line)
        {
            if (!line.empty() && line.back() == '\r')
            {
                line.pop_back();
            }
            return line;
        }

        std::string extractPayload(const std::string& raw)
        {
            const auto separator = raw.find('|');
            if (separator == std::string::npos || separator == 0)
            {
                return raw;
            }

            return raw.substr(separator + 1);
        }

        std::string trimSpace(std::string text)
        {
            while (!text.empty() && std::isspace(static_cast<unsigned char>(text.front())))
            {
                text.erase(text.begin());
            }

            while (!text.empty() && std::isspace(static_cast<unsigned char>(text.back())))
            {
                text.pop_back();
            }

            return text;
        }

        std::string extractCommandName(const std::string& commandText)
        {
            const std::string trimmed = trimSpace(commandText);
            const auto bracket = trimmed.find('(');
            if (bracket == std::string::npos)
            {
                return trimmed;
            }

            return trimSpace(trimmed.substr(0, bracket));
        }

        // Controller echos may use different float precision or omit
        // optional parameters. Match the six motion target values instead
        // of requiring byte-for-byte command equality.
        bool sameMovLTarget(const std::string& sent,const std::string& echoed)
        {
            if(extractCommandName(sent)!="MovL" || extractCommandName(echoed)!="MovL")
                return false;
            const auto numbers=[](const std::string& command,
                                  std::array<double,6>& out)->bool {
                const auto open=command.find('(');
                if(open==std::string::npos)return false;
                auto start=open+1;
                for(int i=0;i<6;++i) {
                    const auto comma=command.find(',',start);
                    const auto close=command.find(')',start);
                    const auto stop=(comma==std::string::npos ||
                        (close!=std::string::npos && close<comma))?close:comma;
                    if(stop==std::string::npos)return false;
                    const std::string token=trimSpace(command.substr(start,stop-start));
                    try {
                        std::size_t n=0;
                        out[i]=std::stod(token,&n);
                        if(n!=token.size() || !std::isfinite(out[i]))return false;
                    } catch(...) {return false;}
                    if(i<5 && stop==close)return false;
                    start=stop+1;
                }
                return true;
            };
            std::array<double,6> expected{},actual{};
            if(!numbers(sent,expected)||!numbers(echoed,actual))return false;
            for(int i=0;i<6;++i)
                if(std::abs(expected[i]-actual[i])>0.02)return false;
            return true;
        }

        double clampValue(double value, double minValue, double maxValue)
        {
            return (value < minValue) ? minValue : ((value > maxValue) ? maxValue : value);
        }

        std::string formatDouble3(double value)
        {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(3) << value;
            return oss.str();
        }

        struct ParsedReply
        {
            bool valid = false;
            int errorId = -1;
            std::vector<double> values;
            std::string commandName;
            std::string messageName;
        };

        ParsedReply parseTransitReply(const std::string& payload)
        {
            ParsedReply parsed;

            std::string text = trimSpace(payload);
            if (!text.empty() && text.back() == ';')
            {
                text.pop_back();
            }

            const auto firstComma = text.find(',');
            if (firstComma == std::string::npos)
            {
                return parsed;
            }

            try
            {
                parsed.errorId = std::stoi(text.substr(0, firstComma));
            }
            catch (...)
            {
                return parsed;
            }

            const auto valueOpen = text.find('{', firstComma + 1);
            if (valueOpen == std::string::npos)
            {
                return parsed;
            }

            const auto valueClose = text.find('}', valueOpen + 1);
            if (valueClose == std::string::npos)
            {
                return parsed;
            }

            const std::string valueBlock = text.substr(valueOpen + 1, valueClose - valueOpen - 1);
            if (!valueBlock.empty())
            {
                size_t start = 0;
                while (start < valueBlock.size())
                {
                    const auto comma = valueBlock.find(',', start);
                    const auto end = (comma == std::string::npos) ? valueBlock.size() : comma;
                    const std::string token = trimSpace(valueBlock.substr(start, end - start));
                    if (!token.empty())
                    {
                        try
                        {
                            parsed.values.push_back(std::stod(token));
                        }
                        catch (...)
                        {
                        }
                    }

                    if (comma == std::string::npos)
                    {
                        break;
                    }

                    start = comma + 1;
                }
            }

            const auto secondComma = text.find(',', valueClose + 1);
            if (secondComma == std::string::npos)
            {
                return parsed;
            }

            parsed.messageName = trimSpace(text.substr(secondComma + 1));
            const auto bracket = parsed.messageName.find('(');
            parsed.commandName = (bracket == std::string::npos)
                ? parsed.messageName
                : parsed.messageName.substr(0, bracket);

            while (!parsed.commandName.empty() && std::isspace(static_cast<unsigned char>(parsed.commandName.back())))
            {
                parsed.commandName.pop_back();
            }

            parsed.valid = !parsed.commandName.empty();
            return parsed;
        }
    }

    struct CommunicationBackend::Impl
    {
        MessageCallback messageCallback;
        ConnectionCallback connectionCallback;
        TextCallback robotStatusCallback;
        TextCallback txCallback;
        TextCallback rxCallback;
        OperationCallback operationCallback;
        JointSolutionCallback jointSolutionCallback;

        std::mutex callbackMutex;

        SOCKET socketHandle = INVALID_SOCKET;
        std::mutex socketMutex;

        std::atomic<bool> connected{ false };
        std::atomic<bool> stopRequested{ false };

        std::thread recvThread;
        std::thread timeoutThread;

        std::string defaultIp = "192.168.100.194";
        std::uint16_t defaultPort = kTransitDefaultPort;

        struct PendingCommand
        {
            bool active = false;
            std::string operation;
            std::string command;
            std::chrono::steady_clock::time_point deadline{};
        };

        PendingCommand pending;
        std::mutex pendingMutex;

        std::mutex robotStateMutex;
        int lastRobotMode = -1;
        bool hasLastPose = false;
        std::array<double, 6> lastPose{ 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };

        std::mutex motionLogMutex;
        std::chrono::steady_clock::time_point lastMotionLogTime{};
        int motionSentSinceLastLog = 0;

        void emitMessage(const std::string& text)
        {
            MessageCallback callback;
            {
                std::lock_guard<std::mutex> lock(callbackMutex);
                callback = messageCallback;
            }

            if (callback)
            {
                callback(text);
            }
        }

        void emitConnection(bool isConnected)
        {
            ConnectionCallback callback;
            {
                std::lock_guard<std::mutex> lock(callbackMutex);
                callback = connectionCallback;
            }

            if (callback)
            {
                callback(isConnected);
            }
        }

        void emitRobotStatus(const std::string& text)
        {
            TextCallback callback;
            {
                std::lock_guard<std::mutex> lock(callbackMutex);
                callback = robotStatusCallback;
            }

            if (callback)
            {
                callback(text);
            }
        }

        void emitTx(const std::string& text)
        {
            TextCallback callback;
            {
                std::lock_guard<std::mutex> lock(callbackMutex);
                callback = txCallback;
            }

            if (callback)
            {
                callback(text);
            }
        }

        void emitRx(const std::string& text)
        {
            TextCallback callback;
            {
                std::lock_guard<std::mutex> lock(callbackMutex);
                callback = rxCallback;
            }

            if (callback)
            {
                callback(text);
            }
        }

        void emitJointSolution(bool success,const std::array<double,6>& joints,const std::string& detail)
        {
            JointSolutionCallback callback;
            {
                std::lock_guard<std::mutex> lock(callbackMutex);
                callback=jointSolutionCallback;
            }
            if(callback)callback(success,joints,detail);
        }

        void emitOperation(const std::string& operation, bool success, const std::string& detail)
        {
            OperationCallback callback;
            {
                std::lock_guard<std::mutex> lock(callbackMutex);
                callback = operationCallback;
            }

            if (callback)
            {
                callback(operation, success, detail);
            }
        }

        bool sendLine(const std::string& line, bool reportTx)
        {
            if (!connected.load(std::memory_order_relaxed))
            {
                emitMessage("发送失败：TCP 未连接。");
                return false;
            }

            std::string payload = line;
            if (payload.empty() || payload.back() != '\n')
            {
                payload.push_back('\n');
            }

            std::lock_guard<std::mutex> lock(socketMutex);
            if (socketHandle == INVALID_SOCKET)
            {
                emitMessage("发送失败：socket 无效。");
                return false;
            }

            if (!connected.load(std::memory_order_relaxed) ||
                !transport::boundedSocketWrite(socketHandle,payload)) {
                // A prefix may already have reached the relay. Never reuse
                // this stream or append a later command to that prefix.
                connected.store(false,std::memory_order_relaxed);
                ::shutdown(socketHandle,SD_BOTH);
                emitMessage("TCP 发送失败或超过100ms，已关闭通路，禁止重放旧目标。");
                return false;
            }

            if (reportTx)
            {
                emitMessage("[TCP-TX] " + line);
                emitTx(line);
            }
            return true;
        }

        void sendMotionCommand(double x, double y, double z)
        {
            if (!connected.load(std::memory_order_relaxed))
            {
                return;
            }

            const double mappedX = clampValue(x, kMotionXMin, kMotionXMax);
            const double mappedY = clampValue(y, kMotionYMin, kMotionYMax);
            const double mappedZ = clampValue(z, kMotionZMin, kMotionZMax);

            const std::string command =
                "ServoP(" + formatDouble3(mappedX) + "," + formatDouble3(mappedY) + "," + formatDouble3(mappedZ) + ",150,0,90)";
            const std::string packet = std::to_string(kRobotMotionPort) + "|" + command;

            if (!sendLine(packet, false))
            {
                return;
            }

            const auto now = std::chrono::steady_clock::now();
            std::lock_guard<std::mutex> lock(motionLogMutex);
            ++motionSentSinceLastLog;
            if (lastMotionLogTime.time_since_epoch().count() == 0 ||
                now - lastMotionLogTime >= std::chrono::seconds(1))
            {
                emitMessage("[MOTION] ServoP 流发送中，本秒已发送 " + std::to_string(motionSentSinceLastLog) + " 条。");
                motionSentSinceLastLog = 0;
                lastMotionLogTime = now;
            }
        }

        void invalidateRobotSnapshot()
        {
            std::lock_guard<std::mutex> lock(robotStateMutex);
            lastRobotMode = -1;
            hasLastPose = false;
            lastPose.fill(0.0);
        }

        void updateRobotSnapshot(const ParsedReply& parsed)
        {
            if (parsed.errorId != 0)
            {
                return;
            }

            std::lock_guard<std::mutex> lock(robotStateMutex);
            if (parsed.commandName == "RobotMode" && !parsed.values.empty())
            {
                lastRobotMode = static_cast<int>(std::llround(parsed.values[0]));
            }
            else if (parsed.commandName == "GetPose" && parsed.values.size() >= 6)
            {
                for (size_t i = 0; i < 6; ++i)
                {
                    lastPose[i] = parsed.values[i];
                }
                hasLastPose = true;
            }
        }

        void finishPendingTimeout()
        {
            std::string operation;
            {
                std::lock_guard<std::mutex> lock(pendingMutex);
                if (!pending.active)
                {
                    return;
                }

                operation = pending.operation;
                pending = {};
            }

            emitOperation(operation, false, "timeout");
            emitMessage("[OP] " + operation + " 超时：等待机械臂回复超时。");
        }

        void finishPendingByReplyObserved(bool success, const std::string& detail)
        {
            std::string operation;
            {
                std::lock_guard<std::mutex> lock(pendingMutex);
                if (!pending.active)
                {
                    return;
                }

                operation = pending.operation;
                pending = {};
            }

            emitOperation(operation, success, detail);
            // IK queries run at the servo cadence: avoid flooding the GUI
            // while preserving every failure and the callback result.
            if(operation=="InverseSolution" && success)return;
            if (success)
            {
                emitMessage("[OP] " + operation + " 执行成功：" + detail);
            }
            else
            {
                emitMessage("[OP] " + operation + " 执行失败：" + detail);
            }
        }

        void finishPendingAsCanceled(const std::string& reason)
        {
            std::string operation;
            {
                std::lock_guard<std::mutex> lock(pendingMutex);
                if (!pending.active)
                {
                    return;
                }

                operation = pending.operation;
                pending = {};
            }

            emitOperation(operation, false, reason);
            emitMessage("[OP] " + operation + " 已取消：" + reason);
        }

        // The relay explicitly promises that this command was not routed.
        // Match the one pending parameterless operation. For ResetRobot,
        // only the explicit duplicate-stop response is nonfatal: the relay
        // already owns a pending stop, and this is NOT an ACK. A failed,
        // ambiguous, or motion-related response still retires the stream.
        bool finishUnroutedOrdinaryRequest(const std::string& rawLine)
        {
            const std::string prefix="ERROR|command_rejected|command=";
            if(rawLine.rfind(prefix,0)!=0)return false;
            const auto split=rawLine.find(",reason=",prefix.size());
            if(split==std::string::npos)return false;
            const auto name=rawLine.substr(prefix.size(),split-prefix.size());
            const auto reasonStart=split+8;
            const auto reasonEnd=rawLine.find(',',reasonStart);
            if(reasonEnd==std::string::npos)return false;
            const auto reason=rawLine.substr(reasonStart,reasonEnd-reasonStart);
            const bool duplicateStop=name=="ResetRobot" && reason=="stop_already_pending";
            if(!duplicateStop) {
                if(reason!="stop_pending" && reason!="robot_port_disconnected")return false;
                static const std::array<const char*,9> ordinary={
                    "PowerOn","EnableRobot","ClearError","StartDrag","StopDrag",
                    "RobotMode","GetPose","GetAngle","GetErrorID"};
                bool allowed=false;
                for(const char* item:ordinary)if(name==item){allowed=true;break;}
                if(!allowed)return false;
            }
            std::string operation;
            {
                std::lock_guard<std::mutex> lock(pendingMutex);
                if(!pending.active || pending.operation!=name ||
                   pending.command!=name+"()")return false;
                operation=pending.operation;
                pending={};
            }
            emitOperation(operation,false,rawLine);
            emitMessage("[OP] "+operation+" 被中转站拒绝（未转发，保留 TCP）："+rawLine);
            return true;
        }

        void onLineReceived(const std::string& rawLine)
        {
            if(rawLine.rfind("ERROR|",0)==0) {
                emitMessage("[RELAY REJECT] "+rawLine);
                if(finishUnroutedOrdinaryRequest(rawLine))return;
                // Unknown, asynchronous, stop or motion errors remain
                // fail-closed. The relay's independent stop still applies.
                std::lock_guard<std::mutex> lock(socketMutex);
                connected.store(false,std::memory_order_relaxed);
                if(socketHandle!=INVALID_SOCKET)::shutdown(socketHandle,SD_BOTH);
                return;
            }
            const std::string detail=extractPayload(rawLine);
            const auto parsed=parseTransitReply(detail.empty()?rawLine:detail);
            // Online ServoP/ServoJ writes have no ordinary pending reply.
            // Some controllers echo success. Such echoes must not consume
            // a pending MovL/InverseSolution/ResetRobot response. Preserve
            // nonzero error replies as asynchronous failures.
            if(parsed.valid &&
               (parsed.commandName=="ServoJ"||parsed.commandName=="ServoP"))
            {
                if(parsed.errorId!=0) {
                    emitMessage("[ONLINE SERVO ERROR] "+parsed.commandName+
                        " ErrorID="+std::to_string(parsed.errorId));
                    emitOperation(parsed.commandName,false,"ErrorID="+
                        std::to_string(parsed.errorId)+" "+parsed.messageName);
                }
                return;
            }
            if(rawLine.find("InverseSolution(")==std::string::npos) {
                emitMessage("[TCP-RX] "+rawLine);
                emitRx(rawLine);
            }
            if(parsed.valid)
                updateRobotSnapshot(parsed);

            bool hasPending = false;
            std::string pendingOperation;
            std::string pendingCommand;
            {
                std::lock_guard<std::mutex> lock(pendingMutex);
                hasPending = pending.active;
                if (hasPending)
                {
                    pendingOperation = pending.operation;
                    pendingCommand = pending.command;
                }
            }

            if (hasPending)
            {
                const std::string expectedCommandName = extractCommandName(pendingCommand);

                if (!parsed.valid)
                {
                    emitMessage("[OP] " + pendingOperation + " 收到未识别回包，继续等待：" + (detail.empty() ? rawLine : detail));
                    return;
                }

                if (!expectedCommandName.empty() && parsed.commandName != expectedCommandName)
                {
                    emitMessage("[OP] " + pendingOperation + " 收到异步回包(" + parsed.commandName + ")，期望 " + expectedCommandName + "，继续等待。");
                    return;
                }

                // A late reply from a previous MovL must never confirm a
                // different movement target. Preserve the one-request slot.
                if(pendingOperation=="MovL" &&
                   !sameMovLTarget(pendingCommand,parsed.messageName))
                {
                    emitMessage("[OP] MovL reply target mismatch; ignoring potentially stale reply");
                    return;
                }
                const bool success = (parsed.errorId == 0);
                if(pendingOperation == "InverseSolution")
                {
                    std::array<double,6> joints{};
                    const bool solutionValid=success && parsed.values.size()==6;
                    if(solutionValid)for(int i=0;i<6;++i)joints[i]=parsed.values[i];
                    bool finiteValues=solutionValid;
                    for(double q:joints)if(!std::isfinite(q))finiteValues=false;
                    finishPendingByReplyObserved(finiteValues,
                        finiteValues ? "IK reply" : "InverseSolution error or incomplete joints");
                    emitJointSolution(finiteValues,joints,
                        finiteValues ? "InverseSolution" : "IK missing/invalid");
                    return;
                }
                if (success)
                {
                    finishPendingByReplyObserved(true, parsed.messageName);
                    emitRobotStatus("命令成功：" + parsed.messageName);
                }
                else
                {
                    finishPendingByReplyObserved(false, "ErrorID=" + std::to_string(parsed.errorId) + " " + parsed.messageName);
                    emitRobotStatus("命令失败：ErrorID=" + std::to_string(parsed.errorId));
                }
                return;
            }

            emitMessage("收到中转站消息：" + (detail.empty() ? rawLine : detail));
        }

        void recvLoop()
        {
            touchpanel::protocol::LegacyReplyFramer framer;
            std::vector<char> recvBuffer(4096);

            while (!stopRequested.load(std::memory_order_relaxed))
            {
                SOCKET currentSocket = INVALID_SOCKET;
                int received = 0;
                {
                    std::lock_guard<std::mutex> lock(socketMutex);
                    if (socketHandle == INVALID_SOCKET)
                    {
                        break;
                    }

                    currentSocket = socketHandle;
                }

                received = ::recv(currentSocket, recvBuffer.data(), static_cast<int>(recvBuffer.size()), 0);

                if (received <= 0)
                {
                    if(received==SOCKET_ERROR && WSAGetLastError()==WSAEWOULDBLOCK) {
                        fd_set readable;FD_ZERO(&readable);FD_SET(currentSocket,&readable);
                        timeval timeout{0,50000};
                        if(::select(0,&readable,nullptr,nullptr,&timeout)>=0)continue;
                    }
                    break;
                }

                std::vector<std::string> frames;
                if (!framer.feed(recvBuffer.data(), static_cast<size_t>(received), frames))
                {
                    emitMessage("TCP 回复超出缓存限制或分帧失败，断开连接。");
                    break;
                }
                for (const auto& frame : frames) onLineReceived(frame);
            }

            if (!stopRequested.load(std::memory_order_relaxed))
            {
                connected.store(false, std::memory_order_relaxed);
                invalidateRobotSnapshot();
                emitConnection(false);
                emitMessage("中转站连接已断开。");
                finishPendingAsCanceled("连接断开，命令未完成。");
            }
        }

        void timeoutLoop()
        {
            unsigned heartbeatTicks=0;
            while (!stopRequested.load(std::memory_order_relaxed))
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                if(!stopRequested.load() && connected.load() && ++heartbeatTicks>=2) {
                    heartbeatTicks=0;
                    sendLine("29999|RelayHeartbeat()",false);
                }

                bool timeout = false;
                {
                    std::lock_guard<std::mutex> lock(pendingMutex);
                    if (pending.active && std::chrono::steady_clock::now() > pending.deadline)
                    {
                        timeout = true;
                    }
                }

                if (timeout)
                {
                    finishPendingTimeout();
                }
            }
        }

        void stopThreads()
        {
            stopRequested.store(true, std::memory_order_relaxed);

            {
                std::lock_guard<std::mutex> lock(socketMutex);
                if (socketHandle != INVALID_SOCKET)
                {
                    ::shutdown(socketHandle, SD_BOTH);
                    ::closesocket(socketHandle);
                    socketHandle = INVALID_SOCKET;
                }
            }

            if (recvThread.joinable())
            {
                recvThread.join();
            }

            if (timeoutThread.joinable())
            {
                timeoutThread.join();
            }
        }

        void sendRobotCommand(const std::string& operation, const std::string& command, int timeoutMs, std::uint16_t port=kRobotControlPort)
        {
            if (!connected.load(std::memory_order_relaxed))
            {
                emitMessage("未连接中转站，无法执行 " + operation + "。");
                emitOperation(operation, false, "TCP 未连接");
                return;
            }

            {
                std::lock_guard<std::mutex> lock(pendingMutex);
                if (pending.active)
                {
                    emitMessage("当前仍有命令在执行，请稍后再试。");
                    emitOperation(operation, false, "上一条命令尚未完成");
                    return;
                }

                pending.active = true;
                pending.operation = operation;
                pending.command = command;
                pending.deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
            }

            const std::string packet = std::to_string(port) + "|" + command;
            // High-rate IK queries are control traffic, not UI trace events.
            // Avoid filling the Qt event queue with one TX log per query.
            if (!sendLine(packet,operation!="InverseSolution"))
            {
                finishPendingAsCanceled("发送失败");
                return;
            }

            if(operation!="InverseSolution")
                emitMessage("已发送 " + command + "，等待机械臂回复...");
        }
    };

    CommunicationBackend::CommunicationBackend()
        : m_impl(new Impl())
    {
        WSADATA wsaData{};
        WSAStartup(MAKEWORD(2, 2), &wsaData);
        m_impl->emitRobotStatus("未知（等待机械臂上报）");
    }

    CommunicationBackend::~CommunicationBackend()
    {
        if (m_impl == nullptr)
        {
            return;
        }

        disconnectTransit();
        WSACleanup();
        delete m_impl;
        m_impl = nullptr;
    }

    void CommunicationBackend::setMessageCallback(MessageCallback callback)
    {
        std::lock_guard<std::mutex> lock(m_impl->callbackMutex);
        m_impl->messageCallback = std::move(callback);
    }

    void CommunicationBackend::setConnectionCallback(ConnectionCallback callback)
    {
        std::lock_guard<std::mutex> lock(m_impl->callbackMutex);
        m_impl->connectionCallback = std::move(callback);
    }

    void CommunicationBackend::setRobotStatusCallback(TextCallback callback)
    {
        std::lock_guard<std::mutex> lock(m_impl->callbackMutex);
        m_impl->robotStatusCallback = std::move(callback);
    }

    void CommunicationBackend::setTcpTxCallback(TextCallback callback)
    {
        std::lock_guard<std::mutex> lock(m_impl->callbackMutex);
        m_impl->txCallback = std::move(callback);
    }

    void CommunicationBackend::setTcpRxCallback(TextCallback callback)
    {
        std::lock_guard<std::mutex> lock(m_impl->callbackMutex);
        m_impl->rxCallback = std::move(callback);
    }

    void CommunicationBackend::setOperationCallback(OperationCallback callback)
    {
        std::lock_guard<std::mutex> lock(m_impl->callbackMutex);
        m_impl->operationCallback = std::move(callback);
    }

    void CommunicationBackend::setJointSolutionCallback(JointSolutionCallback callback)
    {
        std::lock_guard<std::mutex> lock(m_impl->callbackMutex);
        m_impl->jointSolutionCallback=std::move(callback);
    }


    void CommunicationBackend::connectTransit(const std::string& ipOverride, std::uint16_t portOverride)
    {
        const std::string host = ipOverride.empty() ? m_impl->defaultIp : ipOverride;
        const std::uint16_t port = (portOverride == 0) ? m_impl->defaultPort : portOverride;

        disconnectTransitInternal(true);
        m_impl->invalidateRobotSnapshot();

        m_impl->emitMessage("正在连接中转站 " + host + ":" + std::to_string(port) + " ...");

        addrinfo hints{};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_STREAM;
        hints.ai_protocol = IPPROTO_TCP;

        addrinfo* result = nullptr;
        const int resolveRet = getaddrinfo(host.c_str(), std::to_string(port).c_str(), &hints, &result);
        if (resolveRet != 0 || result == nullptr)
        {
            m_impl->emitMessage("地址解析失败。");
            return;
        }

        SOCKET newSocket = ::socket(result->ai_family, result->ai_socktype, result->ai_protocol);
        if (newSocket == INVALID_SOCKET)
        {
            freeaddrinfo(result);
            m_impl->emitMessage("创建 socket 失败。");
            return;
        }

        u_long nonblocking=1;
        if(::ioctlsocket(newSocket,FIONBIO,&nonblocking)==SOCKET_ERROR) {
            freeaddrinfo(result);::closesocket(newSocket);return;
        }
        int connectRet = ::connect(newSocket, result->ai_addr, static_cast<int>(result->ai_addrlen));
        if(connectRet==SOCKET_ERROR && WSAGetLastError()==WSAEWOULDBLOCK) {
            fd_set writable,errors;FD_ZERO(&writable);FD_ZERO(&errors);
            FD_SET(newSocket,&writable);FD_SET(newSocket,&errors);
            timeval timeout{2,0};
            if(::select(0,nullptr,&writable,&errors,&timeout)>0 && FD_ISSET(newSocket,&writable)) {
                int error=0,length=sizeof(error);
                if(::getsockopt(newSocket,SOL_SOCKET,SO_ERROR,reinterpret_cast<char*>(&error),&length)==0 && error==0)
                    connectRet=0;
            }
        }
        freeaddrinfo(result);

        if (connectRet == SOCKET_ERROR)
        {
            ::closesocket(newSocket);
            m_impl->emitMessage("连接中转站失败：" + std::to_string(WSAGetLastError()));
            return;
        }

        // Legacy 8888 carries tiny, latency-sensitive InverseSolution and
        // ServoJ messages over a single TCP connection. Disable Nagle:
        // otherwise small successive writes may be delayed until ACKs arrive
        // and artificially inflate the IK round-trip towards ~500 ms.
        BOOL noDelay=TRUE;
        if(::setsockopt(newSocket,IPPROTO_TCP,TCP_NODELAY,
                        reinterpret_cast<const char*>(&noDelay),
                        static_cast<int>(sizeof(noDelay)))==SOCKET_ERROR)
        {
            const int err=WSAGetLastError();
            ::closesocket(newSocket);
            m_impl->emitMessage("8888 TCP_NODELAY 设置失败，拒绝建立实时控制连接：" +
                                std::to_string(err));
            return;
        }

        {
            std::lock_guard<std::mutex> lock(m_impl->socketMutex);
            m_impl->socketHandle = newSocket;
        }

        m_impl->stopRequested.store(false, std::memory_order_relaxed);
        m_impl->connected.store(true, std::memory_order_relaxed);
        if(!m_impl->sendLine("29999|RelayHeartbeat()",false)) {
            m_impl->stopThreads();
            m_impl->emitConnection(false);
            return;
        }

        m_impl->recvThread = std::thread([this]() { m_impl->recvLoop(); });
        m_impl->timeoutThread = std::thread([this]() { m_impl->timeoutLoop(); });

        m_impl->emitConnection(true);
        m_impl->emitMessage("中转站 TCP 已建立连接。");
    }

    void CommunicationBackend::disconnectTransit()
    {
        disconnectTransitInternal(false);
    }

    void CommunicationBackend::disconnectTransitInternal(bool silentIfNotConnected)
    {
        const bool wasConnected = m_impl->connected.load(std::memory_order_relaxed);
        if (!wasConnected)
        {
            // A failed send/receive still owns joinable threads and a socket.
            m_impl->stopThreads();
            if (!silentIfNotConnected)
            {
                m_impl->emitMessage("当前并未连接中转站。");
            }
            m_impl->finishPendingAsCanceled("连接未建立");
            return;
        }

        m_impl->connected.store(false, std::memory_order_relaxed);
        m_impl->invalidateRobotSnapshot();

        m_impl->stopThreads();

        m_impl->emitConnection(false);
        m_impl->emitMessage("中转站连接已断开。");
        m_impl->finishPendingAsCanceled("连接断开，命令未完成。");
    }

    bool CommunicationBackend::isTransitConnected() const
    {
        return m_impl->connected.load(std::memory_order_relaxed);
    }

    void CommunicationBackend::sendMotion(double x, double y, double z)
    {
        // Deliberately disable the former ServoP production entrypoint.
        // Do not restore ServoP: one-shot MovL and IK-based ServoJ have
        // separate explicit experimental entrypoints.
        (void)x;
        (void)y;
        (void)z;
        m_impl->emitMessage("ServoP 已禁用；请使用受控单步或 ServoJ 入口。");
    }

    void CommunicationBackend::requestInverseSolution(const std::array<double,6>& pose,int user,int tool,
                                                       const std::array<double,6>& seed)
    {
        for(double x:pose)if(!std::isfinite(x))return;
        for(double x:seed)if(!std::isfinite(x))return;
        if(user<0||tool<0)return;
        std::ostringstream c;
        c<<"InverseSolution(";
        for(double x:pose)c<<formatDouble3(x)<<",";
        c<<user<<","<<tool<<",1,{";
        for(std::size_t i=0;i<6;++i) {
            if(i)c<<",";
            c<<formatDouble3(seed[i]);
        }
        c<<"})";
        m_impl->sendRobotCommand("InverseSolution",c.str(),1000);
    }

    void CommunicationBackend::sendLinearStep(const std::array<double,6>& pose,int user,int tool)
    {
        for(double x:pose)if(!std::isfinite(x))return;
        if(user<0||tool<0)return;
        std::ostringstream c;
        c<<"MovL(";
        for(double x:pose)c<<formatDouble3(x)<<",";
        c<<"User="<<user<<",Tool="<<tool<<",SpeedL=10,AccL=10)";
        m_impl->sendRobotCommand("MovL",c.str(),5000,kRobotMotionPort);
    }

    bool CommunicationBackend::sendServoJointTarget(const std::array<double,6>& joints)
    {
        for(double q:joints)if(!std::isfinite(q))return false;
        if(!m_impl->connected.load(std::memory_order_relaxed))return false;
        std::ostringstream c;
        c<<"ServoJ(";
        for(std::size_t i=0;i<6;++i) {
            if(i)c<<",";
            c<<formatDouble3(joints[i]);
        }
        // The 6-joint form works on older V3 controllers.
        // Optional ServoJ parameters require firmware 3.5.5 or newer.
        c<<")";
        // ServoJ does not require blocking for a reply. Some controller
        // firmware still emits success echoes; receive loop drops those only.
        return m_impl->sendLine(std::to_string(kRobotMotionPort)+"|"+c.str(),false);
    }

    CommunicationBackend::ServoPSendResult
    CommunicationBackend::sendServoCartesianTarget(const std::array<double,6>& pose)
    {
        using Code=CommunicationBackend::ServoPSendCode;
        if(!m_impl || !m_impl->connected.load(std::memory_order_relaxed))
            return {Code::Disconnected};
        const auto check=touchpanel::teleop::checkServoPWorkspace(pose);
        if(check.code!=touchpanel::teleop::ServoPWorkspaceCode::Allowed) {
            const Code code=check.code==touchpanel::teleop::ServoPWorkspaceCode::XYZOutside
                ? Code::OutsideWorkspace : Code::InvalidTarget;
            return {code,check.axis,check.value,check.minimum,check.maximum};
        }
        std::ostringstream call;
        call<<"ServoP("<<formatDouble3(pose[0])<<","<<formatDouble3(pose[1])
            <<","<<formatDouble3(pose[2])<<","<<formatDouble3(pose[3])
            <<","<<formatDouble3(pose[4])<<","<<formatDouble3(pose[5])<<")";
        if(!m_impl->sendLine(std::to_string(kRobotMotionPort)+"|"+call.str(),false))
            return {Code::TransportFailed};
        const auto now=std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lock(m_impl->motionLogMutex);
        ++m_impl->motionSentSinceLastLog;
        if(m_impl->lastMotionLogTime.time_since_epoch().count()==0 ||
           now-m_impl->lastMotionLogTime>=std::chrono::seconds(1)) {
            m_impl->emitMessage("[SERVOP TX] 本周期已发送 "+
                std::to_string(m_impl->motionSentSinceLastLog)+
                " 个实时六参数 ServoP 目标（XYZ、Rx/Ry/Rz；无 IK/MovL）。");
            m_impl->motionSentSinceLastLog=0;
            m_impl->lastMotionLogTime=now;
        }
        return {Code::Sent};
    }

    void CommunicationBackend::requestControlledStop()
    {
        // ResetRobot is explicitly documented to stop the robot and clear
        // its planned motion queue. This is NOT a hardware E-stop.
        // Never cancel a stop already in flight and replace it with a
        // second indistinguishable ResetRobot. Keep the original pending
        // request/ACK/deadline while the relay independently enforces stop.
        bool alreadyPending=false;
        {
            std::lock_guard<std::mutex> lock(m_impl->pendingMutex);
            alreadyPending=m_impl->pending.active &&
                m_impl->pending.operation=="ResetRobot" &&
                m_impl->pending.command=="ResetRobot()";
        }
        if(alreadyPending) {
            m_impl->emitMessage("[STOP] ResetRobot 已在等待应答，不重复发送。");
            return;
        }
        m_impl->finishPendingAsCanceled("operator stop");
        m_impl->sendRobotCommand("ResetRobot","ResetRobot()",3000);
    }

    void CommunicationBackend::requestRobotMode()
    {
        m_impl->sendRobotCommand("RobotMode", "RobotMode()", 3000);
    }

    void CommunicationBackend::requestCurrentPose()
    {
        m_impl->sendRobotCommand("GetPose", "GetPose()", 3000);
    }

    bool CommunicationBackend::isRobotModeReady() const
    {
        std::lock_guard<std::mutex> lock(m_impl->robotStateMutex);
        return m_impl->lastRobotMode == 5;
    }

    bool CommunicationBackend::tryGetLastPose(std::array<double, 6>& pose) const
    {
        std::lock_guard<std::mutex> lock(m_impl->robotStateMutex);
        if (!m_impl->hasLastPose)
        {
            return false;
        }

        pose = m_impl->lastPose;
        return true;
    }

    void CommunicationBackend::powerOn()
    {
        m_impl->sendRobotCommand("PowerOn", "PowerOn()", 15000);
    }

    void CommunicationBackend::enableRobot()
    {
        m_impl->sendRobotCommand("EnableRobot", "EnableRobot()", 5000);
    }

    void CommunicationBackend::disableRobot()
    {
        m_impl->sendRobotCommand("DisableRobot", "DisableRobot()", 5000);
    }

    void CommunicationBackend::clearError()
    {
        m_impl->sendRobotCommand("ClearError", "ClearError()", 5000);
    }

    void CommunicationBackend::emergencyStop()
    {
        // Prevent the old single-slot pending request from silently rejecting Stop.
        // This is still a software command, NOT a replacement for physical E-stop.
        m_impl->finishPendingAsCanceled("被软件急停抢占");
        m_impl->sendRobotCommand("EmergencyStop", "EmergencyStop()", 5000);
    }

    void CommunicationBackend::startDrag()
    {
        m_impl->sendRobotCommand("StartDrag", "StartDrag()", 5000);
    }

    void CommunicationBackend::stopDrag()
    {
        m_impl->sendRobotCommand("StopDrag", "StopDrag()", 5000);
    }
}
