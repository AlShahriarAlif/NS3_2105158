#include "ns3/applications-module.h"
#include "ns3/basic-energy-source-helper.h"
#include "ns3/core-module.h"
#include "ns3/energy-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/wifi-module.h"
#include "ns3/wifi-radio-energy-model-helper.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <set>
#include <sstream>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("BtD2dBdrp");

static uint32_t g_pnMaxNum = 30;   // max processed nodes in NEP list
static double g_avgTxTime = 0.050; // average time for a DATA or ACK broadcast (including channel
                                   // access, transmission, reception, and processing)
static double g_avgProcTime =
    0.010; // avg time to process a received DATA or ACK (excluding reception time)
static uint8_t g_maxRetx = 2;       // max retx attempts before giving up on a message
static double g_srrtExtraTtl = 4.0; // srrt theke entry delete er time
static double g_neighborTimeout =
    5.0; // ei koy second er mddhe neighbor theke kono beacon na pele neighbor ke delete kore dibe
static double g_beaconInterval =
    1.0;                     // neighbor discovery er beacon koto second por por pathano hobe
static bool g_quiet = false; // suppress per-packet logs for batch testing
static bool g_demo = false;  // demo mode: detailed human-readable output
static std::map<uint32_t, int> s_demoNepShown; // per-msg NEP drop print count
static std::map<uint32_t, int> s_demoPdtShown; // per-msg PDT drop print count

static std::string
DemoTime()
{
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2) << Simulator::Now().GetSeconds();
    return oss.str();
}

static double g_scrX = 0.2; // 1/5  (Setting 1)
static double g_scrY = 0.6; // 3/5

static uint32_t g_maxAdjacentNodes = 0;

// Global statistics
static uint64_t g_totalDataBroadcasts = 0; // DATA broadcast sends
static uint64_t g_totalAckBroadcasts = 0;  // ACK broadcast sends
static uint64_t g_totalNepDrops = 0;       // packets dropped by NEP
static uint64_t g_totalPdtDrops = 0;       // packets dropped by PDT
static uint64_t g_totalTtlDrops = 0;
static uint64_t g_totalDelivered = 0; // unique messages delivered
static uint64_t g_totalRetx = 0;      // retransmission events
static uint64_t g_totalFailed = 0;    // messages that failed all retx
static uint64_t g_totalForwards = 0;  // DATA forwards by intermediate
static double g_totalDelaySum = 0.0;  // sum of delivery delays
static uint64_t g_totalDataRecv = 0;  // total DATA receptions (before filtering)

// SOS message track
static uint64_t g_totalSosSent = 0;
static uint64_t g_totalSosDelivered = 0;
static double g_sosTotalDelaySum = 0.0;

// Total messages created across all sources
static uint64_t g_totalMsgsSent = 0;

// Track first-delivery per message to avoid double-counting
static std::set<uint32_t> g_deliveredMsgIds;

// Packet types
enum PktType : uint8_t
{
    PKT_DATA = 0,
    PKT_ACK = 1,
    PKT_BEACON = 2
};

//  BDRP Header
class BdrpHeader : public Header
{
  public:
    BdrpHeader() = default;

    static TypeId GetTypeId()
    {
        static TypeId tid = TypeId("ns3::BdrpHeader").SetParent<Header>().SetGroupName("Bdrp");
        return tid;
    }

    TypeId GetInstanceTypeId() const override
    {
        return GetTypeId();
    }

    void SetFields(uint32_t msgId,
                   uint32_t origin,
                   uint32_t sender,
                   uint32_t dest,
                   uint8_t hopCount,
                   uint8_t ttlHops,
                   uint8_t retx,
                   PktType type)
    {
        m_msgId = msgId;
        m_origin = origin;
        m_sender = sender;
        m_dest = dest;
        m_hopCount = hopCount;
        m_ttlHops = ttlHops;
        m_retx = retx;
        m_type = type;
    }

    void AddProcessedNode(uint32_t id)
    {
        if (m_pnodes.size() >= g_pnMaxNum)
        {
            return;
        }
        for (auto& n : m_pnodes)
        {
            if (n == id)
            {
                return;
            }
        }
        m_pnodes.push_back(id);
    }

    void SetProcessedNodes(const std::vector<uint32_t>& v)
    {
        m_pnodes = v;
        if (m_pnodes.size() > g_pnMaxNum)
        {
            m_pnodes.erase(m_pnodes.begin(),
                           m_pnodes.begin() + (int)(m_pnodes.size() - g_pnMaxNum));
        }
    }

    const std::vector<uint32_t>& GetProcessedNodes() const
    {
        return m_pnodes;
    }

    bool IsNodeInList(uint32_t id) const
    {
        for (auto& n : m_pnodes)
        {
            if (n == id)
            {
                return true;
            }
        }
        return false;
    }

    uint32_t GetMsgId() const
    {
        return m_msgId;
    }

    uint32_t GetOrigin() const
    {
        return m_origin;
    }

    uint32_t GetSender() const
    {
        return m_sender;
    }

    uint32_t GetDest() const
    {
        return m_dest;
    }

    uint8_t GetHopCount() const
    {
        return m_hopCount;
    }

    uint8_t GetTtlHops() const
    {
        return m_ttlHops;
    }

    uint8_t GetRetx() const
    {
        return m_retx;
    }

    PktType GetPktType() const
    {
        return m_type;
    }

    void SetSos(bool sos)
    {
        m_isSos = sos;
    }

    bool IsSos() const
    {
        return m_isSos;
    }

    uint32_t GetSerializedSize() const override
    {
        return 22 + (uint32_t)m_pnodes.size() * 4;
    }

    void Serialize(Buffer::Iterator it) const override
    {
        it.WriteHtonU32(m_msgId);
        it.WriteHtonU32(m_origin);
        it.WriteHtonU32(m_sender);
        it.WriteHtonU32(m_dest);
        it.WriteU8(m_hopCount);
        it.WriteU8(m_ttlHops);
        it.WriteU8(m_retx);
        it.WriteU8(static_cast<uint8_t>(m_type));
        it.WriteU8(m_isSos ? 1 : 0);
        it.WriteU8(static_cast<uint8_t>(m_pnodes.size()));
        for (auto& n : m_pnodes)
        {
            it.WriteHtonU32(n);
        }
    }

    uint32_t Deserialize(Buffer::Iterator start) override
    {
        Buffer::Iterator i = start;
        m_msgId = i.ReadNtohU32();
        m_origin = i.ReadNtohU32();
        m_sender = i.ReadNtohU32();
        m_dest = i.ReadNtohU32();
        m_hopCount = i.ReadU8();
        m_ttlHops = i.ReadU8();
        m_retx = i.ReadU8();
        m_type = static_cast<PktType>(i.ReadU8());
        m_isSos = (i.ReadU8() != 0);
        uint8_t cnt = i.ReadU8();
        m_pnodes.clear();
        m_pnodes.reserve(cnt);
        for (uint8_t k = 0; k < cnt; ++k)
        {
            m_pnodes.push_back(i.ReadNtohU32());
        }
        return i.GetDistanceFrom(start);
    }

    void Print(std::ostream& os) const override
    {
        os << "[msg=" << m_msgId << " orig=" << m_origin << " dst=" << m_dest
           << " hop=" << (int)m_hopCount << " retx=" << (int)m_retx << (m_isSos ? " SOS" : "")
           << "]";
    }

  private:
    uint32_t m_msgId{0}, m_origin{0}, m_sender{0}, m_dest{0};
    uint8_t m_hopCount{0}, m_ttlHops{10}, m_retx{0};
    PktType m_type{PKT_DATA};
    bool m_isSos{false};
    std::vector<uint32_t> m_pnodes;
};

// Helpers
struct PdtKey
{
    uint32_t origin, dest, serial;
    uint8_t retx;

    bool operator<(const PdtKey& o) const
    {
        if (origin != o.origin)
        {
            return origin < o.origin;
        }
        if (dest != o.dest)
        {
            return dest < o.dest;
        }
        if (serial != o.serial)
        {
            return serial < o.serial;
        }
        return retx < o.retx;
    }
};

struct SrrtEntry
{
    uint32_t destNode, lastHop;
    Time expiry;
};

struct PendingRetx
{
    uint32_t msgId, dest;
    uint8_t retx;
    BdrpHeader hdr;
    EventId event;
};

//  BDRP Application

class BdrpApp : public Application
{
  public:
    BdrpApp() = default;
    ~BdrpApp() override = default;

    void Setup(uint16_t port,
               bool isSource,
               uint32_t msgCount,
               Time msgInterval,
               uint8_t hopLimit,
               uint32_t totalNodes)
    {
        m_port = port;
        m_isSource = isSource;
        m_msgCount = msgCount;
        m_msgInterval = msgInterval;
        m_hopLimit = hopLimit;
        m_totalNodes = totalNodes;
    }

    static inline std::map<uint32_t, Time> s_createTimes;
    static inline uint32_t s_globalMsgId{1};

    static void ResetStatics()
    {
        s_createTimes.clear();
        s_globalMsgId = 1;
        g_totalDataBroadcasts = 0;
        g_totalAckBroadcasts = 0;
        g_totalNepDrops = 0;
        g_totalPdtDrops = 0;
        g_totalTtlDrops = 0;
        g_totalDelivered = 0;
        g_totalRetx = 0;
        g_totalFailed = 0;
        g_totalForwards = 0;
        g_totalDelaySum = 0.0;
        g_totalDataRecv = 0;
        g_deliveredMsgIds.clear();
        g_totalSosSent = 0;
        g_totalSosDelivered = 0;
        g_sosTotalDelaySum = 0.0;
        g_totalMsgsSent = 0;
    }

  private:
    void StartApplication() override
    {
        m_socket = Socket::CreateSocket(GetNode(), UdpSocketFactory::GetTypeId());
        InetSocketAddress local(Ipv4Address::GetAny(), m_port);
        m_socket->Bind(local);
        m_socket->SetAllowBroadcast(true);
        m_socket->SetRecvCallback(MakeCallback(&BdrpApp::OnReceive, this));

        m_evPdt = Simulator::Schedule(Seconds(2.0), &BdrpApp::ScanPdt, this);
        m_evSrrt = Simulator::Schedule(Seconds(2.0), &BdrpApp::ScanSrrt, this);
        m_evBeacon = Simulator::Schedule(Seconds(g_beaconInterval), &BdrpApp::SendBeacon, this);

        if (m_isSource)
        {
            Simulator::Schedule(Seconds(3.0), &BdrpApp::CreateMessage, this);
        }
    }

    void StopApplication() override
    {
        if (m_socket)
        {
            m_socket->Close();
            m_socket = nullptr;
        }
        Simulator::Cancel(m_evPdt);
        Simulator::Cancel(m_evSrrt);
        Simulator::Cancel(m_evBeacon);
        for (auto& kv : m_pending)
        {
            Simulator::Cancel(kv.second.event);
        }
    }

    void CreateMessage()
    {
        if (m_msgsSent >= m_msgCount)
        {
            return;
        }
        uint32_t myId = GetNode()->GetId();
        uint32_t msgId = s_globalMsgId++;
        ++g_totalMsgsSent;

        // Pick destination
        uint32_t destId;
        if (g_demo)
        {
            // Fixed destinations so demo always shows multi-hop
            uint32_t demoTargets[] = {m_totalNodes - 1, 2, m_totalNodes / 2};
            destId = demoTargets[m_msgsSent % 3];
            if (destId == myId)
            {
                destId = (destId + 1) % m_totalNodes;
            }
        }
        else
        {
            Ptr<UniformRandomVariable> destRv = CreateObject<UniformRandomVariable>();
            do
            {
                destId = destRv->GetInteger(0, m_totalNodes - 1);
            } while (destId == myId);
        }

        BdrpHeader hdr;
        hdr.SetFields(msgId, myId, myId, destId, 0, m_hopLimit, 0, PKT_DATA);
        hdr.AddProcessedNode(myId);

        // SOS priority
        bool isSos;
        if (g_demo)
        {
            isSos = (m_msgsSent == 0); // demo: first message is SOS
        }
        else
        {
            Ptr<UniformRandomVariable> sosRv = CreateObject<UniformRandomVariable>();
            isSos = (sosRv->GetValue(0.0, 1.0) < 0.2);
        }
        hdr.SetSos(isSos);
        if (isSos)
        {
            ++g_totalSosSent;
        }

        Ptr<Packet> pkt = Create<Packet>();
        pkt->AddHeader(hdr);

        if (g_demo)
        {
            NS_LOG_UNCOND("");
            NS_LOG_UNCOND("[" << DemoTime() << "s] Node " << myId << " CREATED msg #" << msgId
                              << " -> Node " << destId
                              << (isSos ? " (SOS message)" : " (normal message)"));
            NS_LOG_UNCOND("        Node " << myId << " BROADCASTS msg #" << msgId
                                          << " (flooding to neighbors)");
        }
        else if (!g_quiet)
        {
            NS_LOG_UNCOND(Simulator::Now().As(Time::S)
                          << "  [SRC" << (isSos ? "/SOS" : "") << "] Node " << myId << " msg "
                          << msgId << " -> " << destId);
        }

        BroadcastData(pkt);
        AddPdtEntry(myId, destId, msgId, 0, false);
        s_createTimes[msgId] = Simulator::Now();

        double Rh = (m_hopLimit / 3.0 + 2.0 * m_hopLimit) * (g_avgTxTime + g_avgProcTime);
        if (isSos)
        {
            Rh *= 0.5; // SOS: faster retransmission timeout
        }
        PendingRetx pr{};
        pr.msgId = msgId;
        pr.dest = destId;
        pr.retx = 0;
        pr.hdr = hdr;
        pr.event = Simulator::Schedule(Seconds(Rh), &BdrpApp::RetxTimeout, this, msgId);
        m_pending[msgId] = pr;

        ++m_msgsSent;
        if (m_msgsSent < m_msgCount)
        {
            Simulator::Schedule(m_msgInterval, &BdrpApp::CreateMessage, this);
        }
    }

    void RetxTimeout(uint32_t msgId)
    {
        auto it = m_pending.find(msgId);
        if (it == m_pending.end())
        {
            return;
        }
        PendingRetx& pr = it->second;
        if (pr.retx >= g_maxRetx)
        {
            ++g_totalFailed;
            if (g_demo)
            {
                NS_LOG_UNCOND("[" << DemoTime() << "s] msg #" << msgId
                                  << " FAILED -- all retransmission attempts exhausted");
            }
            else if (!g_quiet)
            {
                NS_LOG_UNCOND(Simulator::Now().As(Time::S) << "  [FAIL] msg " << msgId);
            }
            m_pending.erase(it);
            return;
        }
        pr.retx++;
        ++g_totalRetx;
        uint32_t myId = GetNode()->GetId();
        bool wasSos = pr.hdr.IsSos();
        BdrpHeader hdr;
        hdr.SetFields(msgId, myId, myId, pr.dest, 0, m_hopLimit, pr.retx, PKT_DATA);
        hdr.SetSos(wasSos);
        hdr.AddProcessedNode(myId);

        Ptr<Packet> pkt = Create<Packet>();
        pkt->AddHeader(hdr);
        if (g_demo)
        {
            NS_LOG_UNCOND("");
            NS_LOG_UNCOND("[" << DemoTime() << "s] No ACK received for msg #" << msgId
                              << " -- RETRANSMITTING (attempt " << (int)pr.retx << "/"
                              << (int)g_maxRetx << ")" << (wasSos ? " [SOS]" : ""));
        }
        else if (!g_quiet)
        {
            NS_LOG_UNCOND(Simulator::Now().As(Time::S)
                          << "  [RETX" << (wasSos ? "/SOS" : "") << "] msg " << msgId
                          << " retx=" << (int)pr.retx);
        }
        BroadcastData(pkt);
        AddPdtEntry(myId, pr.dest, msgId, pr.retx, false);

        double Rh = (m_hopLimit / 3.0 + 2.0 * m_hopLimit) * (g_avgTxTime + g_avgProcTime);
        if (wasSos)
        {
            Rh *= 0.5;
        }
        pr.hdr = hdr;
        pr.event = Simulator::Schedule(Seconds(Rh), &BdrpApp::RetxTimeout, this, msgId);
    }

    void OnReceive(Ptr<Socket> socket)
    {
        Address addr;
        Ptr<Packet> pkt;
        while ((pkt = socket->RecvFrom(addr)))
        {
            if (pkt->GetSize() < 22)
            {
                continue;
            }
            BdrpHeader hdr;
            pkt->RemoveHeader(hdr);
            uint32_t myId = GetNode()->GetId();
            TouchNeighbor(hdr.GetSender());

            if (hdr.GetPktType() == PKT_BEACON)
            {
                continue;
            }
            if (hdr.GetPktType() == PKT_ACK)
            {
                HandleAck(hdr);
                continue;
            }

            ++g_totalDataRecv;
            uint32_t msgId = hdr.GetMsgId();
            uint32_t origin = hdr.GetOrigin();
            uint32_t dest = hdr.GetDest();
            uint8_t hop = hdr.GetHopCount();
            uint8_t ttl = hdr.GetTtlHops();
            uint8_t retx = hdr.GetRetx();

            // NEP
            if (hdr.IsNodeInList(myId))
            {
                ++g_totalNepDrops;
                if (g_demo)
                {
                    int& shown = s_demoNepShown[msgId];
                    ++shown;
                    if (shown <= 2)
                    {
                        NS_LOG_UNCOND("[" << DemoTime() << "s] Node " << myId << " got msg #"
                                          << msgId << " from Node " << hdr.GetSender()
                                          << " -- DROPPED by NEP (already in processed-node list)");
                    }
                    else if (shown == 3)
                    {
                        NS_LOG_UNCOND("        ... more NEP drops for msg #" << msgId);
                    }
                }
                continue;
            }
            // PDT
            PdtKey key{origin, dest, msgId, retx};
            auto pit = m_pdt.find(key);
            if (pit != m_pdt.end() && pit->second > Simulator::Now())
            {
                ++g_totalPdtDrops;
                if (g_demo)
                {
                    int& shown = s_demoPdtShown[msgId];
                    ++shown;
                    if (shown <= 2)
                    {
                        NS_LOG_UNCOND("[" << DemoTime() << "s] Node " << myId << " got msg #"
                                          << msgId << " from Node " << hdr.GetSender()
                                          << " -- DROPPED by PDT (duplicate, already processed)");
                    }
                    else if (shown == 3)
                    {
                        NS_LOG_UNCOND("        ... more PDT drops for msg #" << msgId);
                    }
                }
                continue;
            }
            // TTL
            if (hop >= ttl)
            {
                ++g_totalTtlDrops;
                continue;
            }

            bool isDest = (myId == dest);
            AddPdtEntry(origin, dest, msgId, retx, isDest);

            if (isDest)
            {
                // Only count first delivery per message
                if (g_deliveredMsgIds.insert(msgId).second)
                {
                    ++g_totalDelivered;
                    double delay = 0.0;
                    auto ct = s_createTimes.find(msgId);
                    if (ct != s_createTimes.end())
                    {
                        delay = (Simulator::Now() - ct->second).GetSeconds();
                    }
                    g_totalDelaySum += delay;
                    if (hdr.IsSos())
                    {
                        ++g_totalSosDelivered;
                        g_sosTotalDelaySum += delay;
                    }
                    if (g_demo)
                    {
                        std::string hopStr =
                            (hop == 0) ? "direct" : std::to_string((int)hop) + " hops";
                        NS_LOG_UNCOND("[" << DemoTime() << "s] Node " << myId << " got msg #"
                                          << msgId << " from Node " << hdr.GetSender()
                                          << " -- DELIVERED! (" << hopStr << ", " << std::fixed
                                          << std::setprecision(3) << delay << "s delay)"
                                          << (hdr.IsSos() ? " [SOS]" : ""));
                    }
                    else if (!g_quiet)
                    {
                        NS_LOG_UNCOND("***** DELIVERED" << (hdr.IsSos() ? " [SOS]" : "") << " msg "
                                                        << msgId << " hops=" << (int)hop
                                                        << " delay=" << delay << "s");
                    }
                }
                if (g_demo)
                {
                    NS_LOG_UNCOND("        Node " << myId << " sends ACK for msg #" << msgId
                                                  << " back toward Node " << hdr.GetOrigin());
                }
                SendAck(hdr);
                continue;
            }
            ++g_totalForwards;
            Time fwdDelay = hdr.IsSos() ? SosJitter() : Jitter();
            if (g_demo)
            {
                NS_LOG_UNCOND(
                    "[" << DemoTime() << "s] Node " << myId << " got msg #" << msgId
                        << " from Node " << hdr.GetSender() << " -- forwarding"
                        << (hdr.IsSos() ? " (SOS: to ALL neighbors, " : " (SCR selection, ")
                        << fwdDelay.GetMilliSeconds() << "ms jitter)");
            }
            Simulator::Schedule(fwdDelay, &BdrpApp::ForwardScr, this, hdr);
        }
    }

    void SendAck(const BdrpHeader& dataHdr)
    {
        uint32_t myId = GetNode()->GetId();
        uint8_t h = dataHdr.GetTtlHops();
        uint8_t ackTtl = static_cast<uint8_t>(std::min(255, h / 3 + h));
        BdrpHeader ack;
        ack.SetFields(dataHdr.GetMsgId(),
                      myId,
                      myId,
                      dataHdr.GetOrigin(),
                      0,
                      ackTtl,
                      dataHdr.GetRetx(),
                      PKT_ACK);
        ack.SetSos(dataHdr.IsSos());
        ack.AddProcessedNode(myId);
        Ptr<Packet> pkt = Create<Packet>();
        pkt->AddHeader(ack);
        BroadcastAck(pkt);
    }

    void HandleAck(const BdrpHeader& hdr)
    {
        uint32_t myId = GetNode()->GetId();
        if (hdr.IsNodeInList(myId))
        {
            return;
        }
        PdtKey key{hdr.GetOrigin(), hdr.GetDest(), hdr.GetMsgId(), hdr.GetRetx()};
        auto pit = m_ackPdt.find(key);
        if (pit != m_ackPdt.end() && pit->second > Simulator::Now())
        {
            return;
        }
        if (hdr.GetHopCount() >= hdr.GetTtlHops())
        {
            return;
        }

        double Th = hdr.GetTtlHops() * (g_avgTxTime + g_avgProcTime);
        m_ackPdt[key] = Simulator::Now() + Seconds(Th);

        UpdateSrrt(hdr.GetOrigin(), hdr.GetSender());

        if (myId == hdr.GetDest())
        {
            auto it = m_pending.find(hdr.GetMsgId());
            if (it != m_pending.end())
            {
                if (g_demo)
                {
                    NS_LOG_UNCOND("[" << DemoTime() << "s] Node " << myId << " got ACK for msg #"
                                      << hdr.GetMsgId() << " -- retransmission timer cancelled");
                }
                Simulator::Cancel(it->second.event);
                m_pending.erase(it);
            }
        }
        BdrpHeader fwd;
        fwd.SetFields(hdr.GetMsgId(),
                      hdr.GetOrigin(),
                      myId,
                      hdr.GetDest(),
                      static_cast<uint8_t>(hdr.GetHopCount() + 1),
                      hdr.GetTtlHops(),
                      hdr.GetRetx(),
                      PKT_ACK);
        fwd.SetSos(hdr.IsSos());
        auto pn = hdr.GetProcessedNodes();
        pn.push_back(myId);
        for (auto& nb : m_neighbors)
        {
            pn.push_back(nb.first);
        }
        fwd.SetProcessedNodes(pn);
        Ptr<Packet> pkt = Create<Packet>();
        pkt->AddHeader(fwd);
        Simulator::Schedule(fwd.IsSos() ? SosJitter() : Jitter(),
                            &BdrpApp::DelayedBroadcastAck,
                            this,
                            pkt);
    }

    void ForwardScr(BdrpHeader oldHdr)
    {
        uint32_t myId = GetNode()->GetId();
        uint32_t dest = oldHdr.GetDest();
        uint8_t retx = oldHdr.GetRetx();

        std::vector<uint32_t> U;
        for (auto& nb : m_neighbors)
        {
            if (!oldHdr.IsNodeInList(nb.first))
            {
                U.push_back(nb.first);
            }
        }

        uint32_t Z = (uint32_t)m_neighbors.size();

        std::vector<uint32_t> G;
        for (auto& sr : m_srrt)
        {
            if (sr.destNode == dest && sr.expiry > Simulator::Now())
            {
                if (m_neighbors.count(sr.lastHop))
                {
                    G.push_back(sr.lastHop);
                }
            }
        }

        // K from configurable fractions
        uint32_t K;
        if (retx == 0)
        {
            K = std::max(1u, (uint32_t)(Z * g_scrX));
        }
        else if (retx == 1)
        {
            K = std::max(1u, (uint32_t)(Z * g_scrY));
        }
        else
        {
            K = Z;
        }

        std::vector<uint32_t> V;
        if (G.empty() || retx >= 2)
        {
            V = U;
        }
        else
        {
            std::vector<uint32_t> W;
            for (auto& u : U)
            {
                for (auto& g : G)
                {
                    if (u == g)
                    {
                        W.push_back(u);
                        break;
                    }
                }
            }

            if (K <= (uint32_t)W.size())
            {
                Ptr<UniformRandomVariable> rv = CreateObject<UniformRandomVariable>();
                std::set<uint32_t> chosen;
                uint32_t tries = 0;
                while (chosen.size() < K && tries < K * 10)
                {
                    chosen.insert(W[rv->GetInteger(0, W.size() - 1)]);
                    ++tries;
                }
                V.assign(chosen.begin(), chosen.end());
            }
            else if (K >= (uint32_t)U.size())
            {
                V = U;
            }
            else
            {
                V = W;
                std::vector<uint32_t> UminW;
                for (auto& u : U)
                {
                    bool inW = false;
                    for (auto& w : W)
                    {
                        if (u == w)
                        {
                            inW = true;
                            break;
                        }
                    }
                    if (!inW)
                    {
                        UminW.push_back(u);
                    }
                }
                Ptr<UniformRandomVariable> rv = CreateObject<UniformRandomVariable>();
                uint32_t extra = std::min((uint32_t)UminW.size(), K - (uint32_t)W.size());
                std::set<uint32_t> chosen;
                uint32_t tries = 0;
                while (chosen.size() < extra && tries < extra * 10)
                {
                    chosen.insert(UminW[rv->GetInteger(0, UminW.size() - 1)]);
                    ++tries;
                }
                V.insert(V.end(), chosen.begin(), chosen.end());
            }
        }

        // SOS: override SCR selection – forward to ALL eligible neighbors
        if (oldHdr.IsSos())
        {
            V = U;
        }

        if (V.empty() && !U.empty())
        {
            V = U;
        }
        if (V.empty())
        {
            return;
        }

        BdrpHeader newHdr;
        newHdr.SetFields(oldHdr.GetMsgId(),
                         oldHdr.GetOrigin(),
                         myId,
                         dest,
                         static_cast<uint8_t>(oldHdr.GetHopCount() + 1),
                         oldHdr.GetTtlHops(),
                         retx,
                         PKT_DATA);
        newHdr.SetSos(oldHdr.IsSos());
        auto pn = oldHdr.GetProcessedNodes();
        pn.push_back(myId);
        for (auto& nb : m_neighbors)
        {
            pn.push_back(nb.first);
        }
        std::vector<uint32_t> filtered;
        for (auto& id : pn)
        {
            bool isT = false;
            for (auto& v : V)
            {
                if (id == v)
                {
                    isT = true;
                    break;
                }
            }
            if (!isT)
            {
                filtered.push_back(id);
            }
        }
        newHdr.SetProcessedNodes(filtered);

        Ptr<Packet> pkt = Create<Packet>();
        pkt->AddHeader(newHdr);
        BroadcastData(pkt);
    }

    void AddPdtEntry(uint32_t orig, uint32_t dest, uint32_t serial, uint8_t retx, bool isDest)
    {
        PdtKey key{orig, dest, serial, retx};
        double Th;
        if (isDest)
        {
            Th = (91.0 / 25.0) * (m_hopLimit / 3.0 + 2.0 * m_hopLimit) *
                 (g_avgTxTime + g_avgProcTime);
        }
        else
        {
            Th = m_hopLimit * (g_avgTxTime + g_avgProcTime);
        }
        m_pdt[key] = Simulator::Now() + Seconds(Th);
    }

    void ScanPdt()
    {
        Time now = Simulator::Now();
        for (auto it = m_pdt.begin(); it != m_pdt.end();)
        {
            if (it->second <= now)
            {
                it = m_pdt.erase(it);
            }
            else
            {
                ++it;
            }
        }
        for (auto it = m_ackPdt.begin(); it != m_ackPdt.end();)
        {
            if (it->second <= now)
            {
                it = m_ackPdt.erase(it);
            }
            else
            {
                ++it;
            }
        }
        m_evPdt = Simulator::Schedule(Seconds(2.0), &BdrpApp::ScanPdt, this);
    }

    void UpdateSrrt(uint32_t destNode, uint32_t lastHop)
    {
        if (!m_neighbors.count(lastHop))
        {
            return;
        }
        Time newExp = Simulator::Now() + Seconds(g_srrtExtraTtl);
        for (auto& e : m_srrt)
        {
            if (e.destNode == destNode && e.lastHop == lastHop)
            {
                e.expiry = newExp;
                return;
            }
        }
        m_srrt.push_back({destNode, lastHop, newExp});
    }

    void ScanSrrt()
    {
        Time now = Simulator::Now();
        m_srrt.erase(std::remove_if(m_srrt.begin(),
                                    m_srrt.end(),
                                    [&](const SrrtEntry& e) {
                                        return e.expiry <= now || !m_neighbors.count(e.lastHop);
                                    }),
                     m_srrt.end());
        m_evSrrt = Simulator::Schedule(Seconds(2.0), &BdrpApp::ScanSrrt, this);
    }

    void TouchNeighbor(uint32_t id)
    {
        // If already a neighbor, just update timestamp
        if (m_neighbors.count(id))
        {
            m_neighbors[id] = Simulator::Now();
            return;
        }
        // If max adjacent nodes is set and table is full, reject new neighbor
        if (g_maxAdjacentNodes > 0 && m_neighbors.size() >= g_maxAdjacentNodes)
        {
            return;
        }
        m_neighbors[id] = Simulator::Now();
        if (g_demo && Simulator::Now().GetSeconds() < 3.0)
        {
            NS_LOG_UNCOND("[" << DemoTime() << "s] Node " << GetNode()->GetId()
                              << " found neighbor Node " << id);
        }
    }

    void SendBeacon()
    {
        uint32_t myId = GetNode()->GetId();
        BdrpHeader hdr;
        hdr.SetFields(0, myId, myId, 0, 0, 0, 0, PKT_BEACON);
        Ptr<Packet> pkt = Create<Packet>();
        pkt->AddHeader(hdr);
        Broadcast(pkt);
        Time now = Simulator::Now();
        for (auto it = m_neighbors.begin(); it != m_neighbors.end();)
        {
            if ((now - it->second).GetSeconds() > g_neighborTimeout)
            {
                uint32_t gone = it->first;
                m_srrt.erase(std::remove_if(m_srrt.begin(),
                                            m_srrt.end(),
                                            [&](const SrrtEntry& e) { return e.lastHop == gone; }),
                             m_srrt.end());
                it = m_neighbors.erase(it);
            }
            else
            {
                ++it;
            }
        }
        m_evBeacon = Simulator::Schedule(Seconds(g_beaconInterval), &BdrpApp::SendBeacon, this);
    }

    void Broadcast(Ptr<Packet> pkt)
    {
        InetSocketAddress dst(Ipv4Address("255.255.255.255"), m_port);
        m_socket->SendTo(pkt, 0, dst);
    }

    void BroadcastData(Ptr<Packet> pkt)
    {
        ++g_totalDataBroadcasts;
        Broadcast(pkt);
    }

    void BroadcastAck(Ptr<Packet> pkt)
    {
        ++g_totalAckBroadcasts;
        Broadcast(pkt);
    }

    void DelayedBroadcastAck(Ptr<Packet> pkt)
    {
        BroadcastAck(pkt);
    }

    Time Jitter() const
    {
        Ptr<UniformRandomVariable> rv = CreateObject<UniformRandomVariable>();
        return Seconds(rv->GetValue(0.005, 0.025));
    }

    Time SosJitter() const
    {
        Ptr<UniformRandomVariable> rv = CreateObject<UniformRandomVariable>();
        return Seconds(rv->GetValue(0.001, 0.005)); // SOS: 1-5ms vs 5-25ms normal
    }

    Ptr<Socket> m_socket{nullptr};
    uint16_t m_port{7777};
    bool m_isSource{false};
    uint32_t m_msgCount{3};
    uint32_t m_msgsSent{0};
    Time m_msgInterval{Seconds(4.0)};
    uint8_t m_hopLimit{10};
    uint32_t m_totalNodes{6};

    std::map<PdtKey, Time> m_pdt, m_ackPdt;
    std::vector<SrrtEntry> m_srrt;
    std::map<uint32_t, PendingRetx> m_pending;
    std::map<uint32_t, Time> m_neighbors;
    EventId m_evPdt, m_evSrrt, m_evBeacon;
};

// Demo: print node positions to show mobility
static void
PrintPositions(NodeContainer* nodes, double interval, double endTime)
{
    double now = Simulator::Now().GetSeconds();
    NS_LOG_UNCOND("");
    NS_LOG_UNCOND("--- Node positions at t=" << std::fixed << std::setprecision(1) << now
                                             << "s ---");
    for (uint32_t i = 0; i < nodes->GetN(); ++i)
    {
        Ptr<MobilityModel> mob = nodes->Get(i)->GetObject<MobilityModel>();
        Vector pos = mob->GetPosition();
        NS_LOG_UNCOND("  Node " << i << ": (" << std::fixed << std::setprecision(1) << pos.x << ", "
                                << pos.y << ")");
    }
    if (now + interval < endTime)
    {
        Simulator::Schedule(Seconds(interval), &PrintPositions, nodes, interval, endTime);
    }
}

int
main(int argc, char* argv[])
{
    uint32_t nNodes = 100;
    uint32_t sourceNode = 0;
    uint32_t nMessages = 100;
    double msgInterval = 0.1;
    double range = 25.0;
    double areaSize = 80.0;
    double simTime = 120.0;
    uint32_t hopLimit = 10;
    uint16_t port = 7777;
    double speedMin = 0.0;
    double speedMax = 5.0;
    uint32_t pnMaxNum = 30;
    uint32_t scrXnum = 1, scrXden = 5; // X = 1/5
    uint32_t scrYnum = 3, scrYden = 5; // Y = 3/5
    bool quiet = false;

    CommandLine cmd(__FILE__);
    cmd.AddValue("nNodes", "Number of mobile nodes", nNodes);
    cmd.AddValue("sourceNode", "Source node index", sourceNode);
    cmd.AddValue("nMessages", "Messages from source", nMessages);
    cmd.AddValue("msgInterval", "Seconds between messages", msgInterval);
    cmd.AddValue("range", "BT range (m)", range);
    cmd.AddValue("areaSize", "Square area side (m)", areaSize);
    cmd.AddValue("simTime", "Simulation time (s)", simTime);
    cmd.AddValue("hopLimit", "TTL hops", hopLimit);
    cmd.AddValue("speedMin", "Min speed (m/s)", speedMin);
    cmd.AddValue("speedMax", "Max speed (m/s)", speedMax);
    cmd.AddValue("pnMaxNum", "PN_MAX_NUM for NEP", pnMaxNum);
    cmd.AddValue("scrXnum", "SCR X numerator", scrXnum);
    cmd.AddValue("scrXden", "SCR X denominator", scrXden);
    cmd.AddValue("scrYnum", "SCR Y numerator", scrYnum);
    cmd.AddValue("scrYden", "SCR Y denominator", scrYden);
    uint32_t maxAdjNodes = 0;
    cmd.AddValue("maxAdjNodes", "Max adjacent nodes per node (0=unlimited)", maxAdjNodes);
    uint32_t nFlows = 1;
    cmd.AddValue("nFlows", "Number of source nodes (flows)", nFlows);
    uint32_t totalPps = 0;
    cmd.AddValue("totalPps", "Total packets per second (0=use msgInterval)", totalPps);
    bool enableEnergy = false;
    cmd.AddValue("enableEnergy", "Enable WiFi energy model", enableEnergy);
    uint32_t packetSize = 64;
    cmd.AddValue("packetSize", "Virtual packet payload size in bytes", packetSize);
    cmd.AddValue("quiet", "Suppress per-packet logs", quiet);
    bool demo = false;
    cmd.AddValue("demo", "Demo mode: few nodes, detailed output for presentation", demo);
    cmd.Parse(argc, argv);

    // Demo mode: override parameters for clean presentation
    if (demo)
    {
        nNodes = 6;
        nMessages = 3;
        msgInterval = 5.0;
        areaSize = 40.0;
        speedMin = 0.0;
        speedMax = 1.5;
        simTime = 30.0;
        hopLimit = 10;
        range = 25.0;
        nFlows = 1;
        sourceNode = 0;
        quiet = false;
        g_demo = true;
    }

    // If totalPps specified, compute per-source interval and message count
    if (totalPps > 0 && nFlows > 0)
    {
        double perSourcePps = (double)totalPps / (double)nFlows;
        if (perSourcePps > 0)
        {
            msgInterval = 1.0 / perSourcePps;
        }
        double trafficDuration = simTime - 3.0; // warmup=3s
        nMessages = (uint32_t)(trafficDuration * perSourcePps);
        if (nMessages < 1)
        {
            nMessages = 1;
        }
    }

    // Apply to globals
    g_pnMaxNum = pnMaxNum;
    g_scrX = (double)scrXnum / (double)scrXden;
    g_scrY = (double)scrYnum / (double)scrYden;
    g_quiet = quiet;
    g_maxAdjacentNodes = maxAdjNodes;
    BdrpApp::ResetStatics();

    // Nodes
    NodeContainer nodes;
    nodes.Create(nNodes);

    // WiFi (emulating BT)
    WifiHelper wifi;
    wifi.SetStandard(WIFI_STANDARD_80211g);
    wifi.SetRemoteStationManager("ns3::ConstantRateWifiManager",
                                 "DataMode",
                                 StringValue("ErpOfdmRate6Mbps"),
                                 "ControlMode",
                                 StringValue("ErpOfdmRate6Mbps"));
    YansWifiPhyHelper phy;
    YansWifiChannelHelper channel;
    channel.SetPropagationDelay("ns3::ConstantSpeedPropagationDelayModel");
    channel.AddPropagationLoss("ns3::RangePropagationLossModel", "MaxRange", DoubleValue(range));
    phy.SetChannel(channel.Create());
    WifiMacHelper mac;
    mac.SetType("ns3::AdhocWifiMac");
    NetDeviceContainer devices = wifi.Install(phy, mac, nodes);

    // Internet
    InternetStackHelper internet;
    internet.Install(nodes);
    Ipv4AddressHelper ipv4;
    ipv4.SetBase("10.0.0.0", "255.255.255.0");
    ipv4.Assign(devices);

    // Mobility
    MobilityHelper mobility;
    Ptr<ListPositionAllocator> initPos = CreateObject<ListPositionAllocator>();
    uint32_t cols = (uint32_t)std::ceil(std::sqrt((double)nNodes));
    double spacing = areaSize / (cols + 1);
    for (uint32_t i = 0; i < nNodes; ++i)
    {
        initPos->Add(Vector(spacing * ((i % cols) + 1), spacing * ((i / cols) + 1), 0.0));
    }
    mobility.SetPositionAllocator(initPos);

    if (speedMax <= 0.0)
    {
        // Static nodes
        mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    }
    else
    {
        std::string sMin = std::to_string(speedMin);
        std::string sMax = std::to_string(speedMax);
        Ptr<RandomRectanglePositionAllocator> wpAlloc =
            CreateObject<RandomRectanglePositionAllocator>();
        wpAlloc->SetAttribute("X",
                              StringValue("ns3::UniformRandomVariable[Min=0.0|Max=" +
                                          std::to_string(areaSize) + "]"));
        wpAlloc->SetAttribute("Y",
                              StringValue("ns3::UniformRandomVariable[Min=0.0|Max=" +
                                          std::to_string(areaSize) + "]"));
        mobility.SetMobilityModel(
            "ns3::RandomWaypointMobilityModel",
            "Speed",
            StringValue("ns3::UniformRandomVariable[Min=" + sMin + "|Max=" + sMax + "]"),
            "Pause",
            StringValue("ns3::UniformRandomVariable[Min=0.0|Max=1.0]"),
            "PositionAllocator",
            PointerValue(wpAlloc));
    }
    mobility.Install(nodes);

    // Energy model (optional)
    ns3::energy::EnergySourceContainer energySources;
    if (enableEnergy)
    {
        BasicEnergySourceHelper energyHelper;
        energyHelper.Set("BasicEnergySourceInitialEnergyJ", DoubleValue(300.0));
        energySources = energyHelper.Install(nodes);

        WifiRadioEnergyModelHelper radioHelper;
        radioHelper.Set("TxCurrentA", DoubleValue(0.380));
        radioHelper.Set("RxCurrentA", DoubleValue(0.313));
        radioHelper.Set("IdleCurrentA", DoubleValue(0.273));
        radioHelper.Set("SleepCurrentA", DoubleValue(0.033));
        radioHelper.Install(devices, energySources);
    }

    // BDRP app on all nodes
    for (uint32_t i = 0; i < nNodes; ++i)
    {
        bool isSource;
        if (nFlows <= 1)
        {
            isSource = (i == sourceNode);
        }
        else
        {
            isSource = (i < nFlows);
        }
        Ptr<BdrpApp> app = CreateObject<BdrpApp>();
        app->Setup(port,
                   isSource,
                   nMessages,
                   Seconds(msgInterval),
                   static_cast<uint8_t>(hopLimit),
                   nNodes);
        nodes.Get(i)->AddApplication(app);
        app->SetStartTime(Seconds(0.5));
        app->SetStopTime(Seconds(simTime));
    }

    if (g_demo)
    {
        NS_LOG_UNCOND("BDRP Protocol Demonstration");
        NS_LOG_UNCOND("Nodes: " << nNodes << " | Area: " << areaSize << "x" << areaSize
                                << "m | Range: " << range << "m | Speed: " << speedMin << "-"
                                << speedMax << " m/s");
        NS_LOG_UNCOND("Messages: " << nMessages << " from Node " << sourceNode << " | Interval: "
                                   << msgInterval << "s | Hop limit: " << hopLimit);
        NS_LOG_UNCOND("");
        // Print positions twice to show mobility
        Simulator::Schedule(Seconds(6.0), &PrintPositions, &nodes, 8.0, simTime);
    }
    else if (!quiet)
    {
        NS_LOG_UNCOND("BDRP Test | Nodes=" << nNodes << " Msgs=" << nMessages << " PN=" << pnMaxNum
                                           << " Speed=" << speedMin << "-" << speedMax
                                           << " Area=" << areaSize << " SCR_X=" << g_scrX
                                           << " SCR_Y=" << g_scrY);
    }

    Simulator::Stop(Seconds(simTime));
    Simulator::Run();

    // Collect energy BEFORE Destroy (energy sources need valid state)
    double totalEnergyJ = 0.0;
    double initialEnergy_val = 300.0;
    if (enableEnergy)
    {
        for (uint32_t i = 0; i < energySources.GetN(); ++i)
        {
            totalEnergyJ += (initialEnergy_val - energySources.Get(i)->GetRemainingEnergy());
        }
    }

    Simulator::Destroy();

    // Compute metrics
    uint64_t totalSent = g_totalMsgsSent;
    double arrivingRate = (totalSent > 0) ? (double)g_totalDelivered / totalSent * 100.0 : 0.0;
    double avgDelay = (g_totalDelivered > 0) ? g_totalDelaySum / g_totalDelivered : 0.0;
    double retxRate = (totalSent > 0) ? (double)g_totalRetx / totalSent * 100.0 : 0.0;
    double nonArrRate = (totalSent > 0) ? (double)g_totalFailed / totalSent * 100.0 : 0.0;
    double dropRatio = 100.0 - arrivingRate;
    double trafficDuration = simTime - 3.0;
    double throughputKbps = (trafficDuration > 0) ? (double)g_totalDelivered * packetSize * 8.0 /
                                                        trafficDuration / 1000.0
                                                  : 0.0;

    // NEP reduction = NEP_drops / total DATA receptions (before any filtering)
    double nepReduction =
        (g_totalDataRecv > 0) ? (double)g_totalNepDrops / g_totalDataRecv * 100.0 : 0.0;

    // SCR reduction = 1 - (actual forwards / total that passed NEP+PDT)
    uint64_t passedFilters = g_totalDelivered + g_totalForwards;
    double scrReduction =
        (g_totalDataRecv > 0) ? (1.0 - (double)passedFilters / g_totalDataRecv) * 100.0 : 0.0;

    // Total transmission reduction (NEP+PDT combined)
    double totalReduction = (g_totalDataRecv > 0)
                                ? (double)(g_totalNepDrops + g_totalPdtDrops + g_totalTtlDrops) /
                                      g_totalDataRecv * 100.0
                                : 0.0;

    // Network workload: average data broadcasts per node
    double workload = (nNodes > 0) ? (double)g_totalDataBroadcasts / nNodes : 0.0;

    // SOS metrics
    double sosAvgDelay = (g_totalSosDelivered > 0) ? g_sosTotalDelaySum / g_totalSosDelivered : 0.0;

    // CSV output
    if (!g_demo)
    {
        std::cout << "CSV," << nNodes << "," << nMessages << "," << pnMaxNum << "," << speedMin
                  << "," << speedMax << "," << areaSize << "," << g_scrX << "," << g_scrY << ","
                  << maxAdjNodes << "," << g_totalDataBroadcasts << "," << g_totalDataRecv << ","
                  << g_totalNepDrops << "," << g_totalPdtDrops << "," << g_totalTtlDrops << ","
                  << g_totalDelivered << "," << g_totalForwards << "," << g_totalRetx << ","
                  << g_totalFailed << "," << std::fixed << arrivingRate << "," << avgDelay << ","
                  << nepReduction << "," << totalReduction << "," << retxRate << "," << nonArrRate
                  << "," << workload << "," << g_totalSosSent << "," << g_totalSosDelivered << ","
                  << sosAvgDelay << std::endl;
    }

    // CSV_STATIC output for static/parametric experiments
    if (!g_demo && (enableEnergy || nFlows > 1 || totalPps > 0))
    {
        std::cout << "CSV_STATIC," << nNodes << "," << nFlows << "," << totalPps << ","
                  << std::fixed << std::setprecision(2) << areaSize << "," << range << ","
                  << throughputKbps << "," << (avgDelay * 1000.0) << "," << arrivingRate << ","
                  << dropRatio << "," << totalEnergyJ << std::endl;
    }

    if (g_demo)
    {
        NS_LOG_UNCOND("");

        NS_LOG_UNCOND("Messages created:  " << totalSent);
        NS_LOG_UNCOND("Delivered:         " << g_totalDelivered << "/" << totalSent);
        NS_LOG_UNCOND("Failed:            " << g_totalFailed);
        NS_LOG_UNCOND("Retransmissions:   " << g_totalRetx);
        NS_LOG_UNCOND("Avg delay:         " << std::fixed << std::setprecision(3) << avgDelay
                                            << "s");
        NS_LOG_UNCOND("NEP drops:         " << g_totalNepDrops
                                            << " (duplicates caught by processed-node list)");
        NS_LOG_UNCOND("PDT drops:         " << g_totalPdtDrops
                                            << " (duplicates caught by processed-data table)");
        NS_LOG_UNCOND("SOS sent:          " << g_totalSosSent
                                            << " | SOS delivered: " << g_totalSosDelivered);
        if (g_totalSosDelivered > 0)
        {
            NS_LOG_UNCOND("SOS avg delay:     " << std::fixed << std::setprecision(3) << sosAvgDelay
                                                << "s");
        }
        double normalDelivered = (double)(g_totalDelivered - g_totalSosDelivered);
        double normalDelaySum = g_totalDelaySum - g_sosTotalDelaySum;
        if (normalDelivered > 0 && g_totalSosDelivered > 0)
        {
            double normalAvg = normalDelaySum / normalDelivered;
            NS_LOG_UNCOND("Normal avg delay:  " << std::fixed << std::setprecision(3) << normalAvg
                                                << "s");
            if (sosAvgDelay > 0)
            {
                NS_LOG_UNCOND("  -> SOS was " << std::fixed << std::setprecision(1)
                                              << (normalAvg / sosAvgDelay)
                                              << "x faster than normal messages");
            }
        }
    }
    else if (!quiet)
    {
        NS_LOG_UNCOND("");

        NS_LOG_UNCOND("Messages sent:        " << totalSent);
        NS_LOG_UNCOND("Delivered:            " << g_totalDelivered << " (" << arrivingRate << "%)");
        NS_LOG_UNCOND("Failed:               " << g_totalFailed << " (" << nonArrRate << "%)");
        NS_LOG_UNCOND("Retransmissions:      " << g_totalRetx << " (" << retxRate << "%)");
        NS_LOG_UNCOND("Avg delay:            " << avgDelay << " s");
        NS_LOG_UNCOND("DATA broadcasts:      " << g_totalDataBroadcasts);
        NS_LOG_UNCOND("DATA receptions:      " << g_totalDataRecv);
        NS_LOG_UNCOND("NEP drops:            " << g_totalNepDrops << " (" << nepReduction << "%)");
        NS_LOG_UNCOND("PDT drops:            " << g_totalPdtDrops);
        NS_LOG_UNCOND("Total reduction:      " << totalReduction << "%");
        NS_LOG_UNCOND("Workload/node:        " << workload);
        NS_LOG_UNCOND("SOS sent:             " << g_totalSosSent);
        NS_LOG_UNCOND(
            "SOS delivered:        "
            << g_totalSosDelivered << " ("
            << (g_totalSosSent > 0 ? (double)g_totalSosDelivered / g_totalSosSent * 100.0 : 0.0)
            << "%)");
        NS_LOG_UNCOND("SOS avg delay:        " << sosAvgDelay << " s");
        NS_LOG_UNCOND("Throughput:           " << throughputKbps << " kbps");
        if (enableEnergy)
        {
            NS_LOG_UNCOND("Energy consumed:      " << totalEnergyJ << " J");
        }
    }

    return 0;
}
