// this is our innovation.


#include "ns3/aomdv-helper.h"
#include "ns3/aomdv-routing-protocol.h"
#include "ns3/applications-module.h"
#include "ns3/command-line.h"
#include "ns3/core-module.h"
#include "ns3/energy-module.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/internet-module.h"
#include "ns3/ipv4-list-routing-helper.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/random-variable-stream.h"
#include "ns3/wifi-module.h"
#include "ns3/netanim-module.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE ("CleaAodvEnergySim");

class EnergyAwareController
{
public:
  EnergyAwareController (NodeContainer nodes,
                         const std::vector<Ptr<LiIonEnergySource>> &sources,
                         const std::map<uint32_t, Ptr<aomdv::RoutingProtocol>> &protocols,
                         const std::vector<Ptr<WifiPhy>> &phys,
                         Time period,
                         Time predictionWindow,
                         double softEnergyLimit,
                         double scoreThreshold,
                         double maxInitialEnergy,
                         double maxSpeed,
                         double maxDistance,
                         double minTxPowerDbm,
                         double maxTxPowerDbm,
                         const std::string &logPath)
    : m_nodes (nodes),
      m_sources (sources),
      m_protocols (protocols),
      m_phys (phys),
      m_period (period),
      m_predictionWindow (predictionWindow),
      m_softEnergyLimit (softEnergyLimit),
      m_scoreThreshold (scoreThreshold),
      m_maxInitialEnergy (std::max (maxInitialEnergy, 1e-3)),
      m_maxSpeed (std::max (maxSpeed, 0.1)),
      m_maxDistance (std::max (maxDistance, 1.0)),
      m_minTxPowerDbm (minTxPowerDbm),
      m_maxTxPowerDbm (std::max (maxTxPowerDbm, minTxPowerDbm)),
      m_logPath (logPath)
  {
    if (!m_logPath.empty ())
      {
        m_log.open (m_logPath.c_str (), std::ios::out);
        if (m_log.is_open ())
          {
            m_log << "time_s,node,energy_J,speed_mps,avg_distance_m,tta_s,score,predicted_low,forwarder\n";
          }
      }
  }

  ~EnergyAwareController ()
  {
    if (m_log.is_open ())
      {
        m_log.close ();
      }
    if (m_event.IsRunning ())
      {
        m_event.Cancel ();
      }
  }

  void Start (Time delay)
  {
    m_lastSample = Seconds (0);
    m_event = Simulator::Schedule (delay, &EnergyAwareController::Sample, this);
  }

private:
  double
  ComputeAverageDistance (uint32_t index) const
  {
    Ptr<MobilityModel> ref = m_nodes.Get (index)->GetObject<MobilityModel> ();
    if (ref == nullptr)
      {
        return m_maxDistance;
      }
    Vector refPos = ref->GetPosition ();
    double accum = 0.0;
    uint32_t considered = 0;
    for (uint32_t i = 0; i < m_nodes.GetN (); ++i)
      {
        if (i == index)
          {
            continue;
          }
        Ptr<MobilityModel> other = m_nodes.Get (i)->GetObject<MobilityModel> ();
        if (other == nullptr)
          {
            continue;
          }
        double dist = CalculateDistance (refPos, other->GetPosition ());
        accum += dist;
        ++considered;
      }
    if (considered == 0)
      {
        return m_maxDistance;
      }
    return accum / considered;
  }

  void
  Sample ()
  {
    Time now = Simulator::Now ();
    double dt =
      (m_lastSample.IsZero () ? 0.0 : (now - m_lastSample).GetSeconds ());

    for (uint32_t idx = 0; idx < m_nodes.GetN () && idx < m_sources.size ();
         ++idx)
      {
        Ptr<Node> node = m_nodes.Get (idx);
        uint32_t nodeId = node->GetId ();
        Ptr<LiIonEnergySource> source = m_sources[idx];
        if (source == nullptr)
          {
            continue;
          }

        double energy = source->GetRemainingEnergy ();
        Ptr<MobilityModel> model = node->GetObject<MobilityModel> ();
        Vector velocity = model ? model->GetVelocity () : Vector (0, 0, 0);
        double speed = std::sqrt (velocity.x * velocity.x + velocity.y * velocity.y
                                  + velocity.z * velocity.z);
        double avgDistance = ComputeAverageDistance (idx);

        double energyScore = std::min (energy / m_maxInitialEnergy, 1.0);
        double mobilityScore = 1.0 - std::min (speed / m_maxSpeed, 1.0);
        double distanceScore = 1.0 - std::min (avgDistance / m_maxDistance, 1.0);
        double compositeScore =
          0.5 * energyScore + 0.2 * mobilityScore + 0.3 * distanceScore;

        double predictedTta = std::numeric_limits<double>::infinity ();
        auto it = m_lastEnergy.find (nodeId);
        if (dt > 0 && it != m_lastEnergy.end ())
          {
            double rate = (it->second - energy) / dt;
            if (rate > 1e-6)
              {
                predictedTta = energy / rate;
              }
          }

        bool predictedLow =
          (energy <= m_softEnergyLimit
           || predictedTta < m_predictionWindow.GetSeconds ());
        bool enableForward =
          (compositeScore >= m_scoreThreshold) && !predictedLow;

        auto protoIt = m_protocols.find (nodeId);
        if (protoIt != m_protocols.end ())
          {
            auto stateIt = m_forwardingState.find (nodeId);
            bool currentState = (stateIt == m_forwardingState.end ()) ? true : stateIt->second;
            if (currentState != enableForward)
              {
                protoIt->second->SetBroadcastEnable (enableForward);
                protoIt->second->SetHelloEnable (enableForward);
                m_forwardingState[nodeId] = enableForward;
              }
            else if (stateIt == m_forwardingState.end ())
              {
                // 记录初始状态，确保后续根据参数能正确触发切换
                m_forwardingState[nodeId] = currentState;
              }
          }

        if (idx < m_phys.size ())
          {
            Ptr<WifiPhy> phy = m_phys[idx];
            if (phy)
              {
                double boundedScore = std::max (0.0, std::min (compositeScore, 1.0));
                double targetDbm =
                  m_minTxPowerDbm
                  + (m_maxTxPowerDbm - m_minTxPowerDbm) * boundedScore;
                phy->SetTxPowerStart (targetDbm);
                phy->SetTxPowerEnd (targetDbm);
              }
          }

        m_lastEnergy[nodeId] = energy;
        if (m_log.is_open ())
          {
            m_log << now.GetSeconds () << "," << nodeId << "," << energy << ","
                  << speed << "," << avgDistance << "," << predictedTta << ","
                  << compositeScore << "," << (predictedLow ? 1 : 0) << ","
                  << (enableForward ? 1 : 0) << "\n";
          }
      }

    m_lastSample = now;
    m_event = Simulator::Schedule (m_period, &EnergyAwareController::Sample, this);
  }

private:
  NodeContainer m_nodes;
  std::vector<Ptr<LiIonEnergySource>> m_sources;
  std::map<uint32_t, Ptr<aomdv::RoutingProtocol>> m_protocols;
  std::vector<Ptr<WifiPhy>> m_phys;
  Time m_period;
  Time m_predictionWindow;
  double m_softEnergyLimit;
  double m_scoreThreshold;
  double m_maxInitialEnergy;
  double m_maxSpeed;
  double m_maxDistance;
  double m_minTxPowerDbm;
  double m_maxTxPowerDbm;
  std::string m_logPath;
  std::ofstream m_log;
  std::map<uint32_t, double> m_lastEnergy;
  std::map<uint32_t, bool> m_forwardingState;
  Time m_lastSample;
  EventId m_event;
};

class EnergySharingManager
{
public:
  EnergySharingManager (NodeContainer nodes,
                        const std::vector<Ptr<LiIonEnergySource>> &sources,
                        Time period,
                        double shareRadius,
                        double maxShareJ,
                        double lowFraction,
                        double highFraction,
                        double guardFraction)
    : m_nodes (nodes),
      m_sources (sources),
      m_period (period),
      m_shareRadius (std::max (shareRadius, 0.0)),
      m_maxShareJ (std::max (maxShareJ, 0.0)),
      m_lowFraction (std::max (0.0, std::min (lowFraction, 1.0))),
      m_highFraction (std::max (0.0, std::min (highFraction, 1.0))),
      m_guardFraction (std::max (0.0, std::min (guardFraction, 1.0)))
  {
  }

  ~EnergySharingManager ()
  {
    if (m_event.IsRunning ())
      {
        m_event.Cancel ();
      }
  }

  void Start (Time delay)
  {
    m_event = Simulator::Schedule (delay, &EnergySharingManager::Share, this);
  }

private:
  void
  Share ()
  {
    struct Candidate
    {
      uint32_t index;
      double fraction;
    };

    std::vector<Candidate> donors;
    std::vector<Candidate> receivers;

    for (uint32_t idx = 0; idx < m_nodes.GetN () && idx < m_sources.size (); ++idx)
      {
        Ptr<LiIonEnergySource> source = m_sources[idx];
        if (!source)
          {
            continue;
          }
        double fraction = source->GetEnergyFraction ();
        if (fraction >= m_highFraction)
          {
            donors.push_back ({idx, fraction});
          }
        else if (fraction <= m_lowFraction)
          {
            receivers.push_back ({idx, fraction});
          }
      }

    for (auto &receiver : receivers)
      {
        Ptr<MobilityModel> recvMob = m_nodes.Get (receiver.index)->GetObject<MobilityModel> ();
        if (!recvMob)
          {
            continue;
          }
        Candidate *bestDonor = nullptr;
        double bestScore = std::numeric_limits<double>::max ();
        for (auto &donor : donors)
          {
            Ptr<MobilityModel> donorMob = m_nodes.Get (donor.index)->GetObject<MobilityModel> ();
            if (!donorMob)
              {
                continue;
              }
            double dist = CalculateDistance (recvMob->GetPosition (), donorMob->GetPosition ());
            if (dist <= m_shareRadius && dist < bestScore)
              {
                bestScore = dist;
                bestDonor = &donor;
              }
          }
        if (!bestDonor)
          {
            continue;
          }
        Ptr<LiIonEnergySource> donorSource = m_sources[bestDonor->index];
        Ptr<LiIonEnergySource> recvSource = m_sources[receiver.index];
        if (!donorSource || !recvSource)
          {
            continue;
          }

        double donorRemaining = donorSource->GetRemainingEnergy ();
        double donorSafe = donorSource->GetInitialEnergy () * m_guardFraction;
        double available = std::max (0.0, donorRemaining - donorSafe);

        double receiverTarget = recvSource->GetInitialEnergy () * m_lowFraction;
        double receiverRemaining = recvSource->GetRemainingEnergy ();
        double needed = std::max (0.0, receiverTarget - receiverRemaining);

        double transfer = std::min ({available, needed, m_maxShareJ});
        if (transfer <= 0.0)
          {
            continue;
          }
        donorSource->DecreaseRemainingEnergy (transfer);
        recvSource->IncreaseRemainingEnergy (transfer);
      }

    m_event = Simulator::Schedule (m_period, &EnergySharingManager::Share, this);
  }

  NodeContainer m_nodes;
  std::vector<Ptr<LiIonEnergySource>> m_sources;
  Time m_period;
  double m_shareRadius;
  double m_maxShareJ;
  double m_lowFraction;
  double m_highFraction;
  double m_guardFraction;
  EventId m_event;
};

static Ptr<aomdv::RoutingProtocol>
GetAomdv (Ptr<Node> node)
{
  Ptr<Ipv4> ipv4 = node->GetObject<Ipv4> ();
  if (!ipv4)
    {
      return nullptr;
    }
  Ptr<Ipv4RoutingProtocol> proto = ipv4->GetRoutingProtocol ();
  Ptr<aomdv::RoutingProtocol> direct = DynamicCast<aomdv::RoutingProtocol> (proto);
  if (direct)
    {
      return direct;
    }
  Ptr<Ipv4ListRouting> list = DynamicCast<Ipv4ListRouting> (proto);
  if (!list)
    {
      return nullptr;
    }
  for (uint32_t i = 0; i < list->GetNRoutingProtocols (); ++i)
    {
      int16_t priority;
      Ptr<Ipv4RoutingProtocol> listProto = list->GetRoutingProtocol (i, priority);
      Ptr<aomdv::RoutingProtocol> rp = DynamicCast<aomdv::RoutingProtocol> (listProto);
      if (rp)
        {
          return rp;
        }
    }
  return nullptr;
}

int
main (int argc, char *argv[])
{
  uint32_t numNodes = 40;
  double areaSide = 80.0; // meters
  double simTime = 250.0;
  uint32_t packetSize = 2048;
  double offeredLoadKbps = 256.0;
  uint32_t sourceNode = 0;
  uint32_t sinkNode = 1;
  //增大默认初始能量(A large default initial energy)
  //避免触发底层 Wifi 能量耗尽导致的 PHY 关闭断言
  //Avoid triggering PHY shutdown assertions caused by low-level WiFi energy depletion
  double maxInitialEnergy = 1000.0;
  double samplePeriod = 1.0;
  double predictionWindow = 15.0;
  double softEnergyLimit = 5.0;
  double scoreThreshold = 0.45;
  double minSpeed = 1.0;
  double maxSpeed = 8.0;
  double pauseTime = 1.0;
  bool enablePcap = false;
  double minTxPowerDbm = 23.0;
  double maxTxPowerDbm = 30.0;
  uint64_t runSeed = 12345;
  std::string nodeLogPath = "clea-node-metrics.csv";
  double shareInterval = 5.0;
  double shareRadius = 60.0;
  double shareMaxJ = 3.0;
  double shareLowFraction = 0.25;
  double shareHighFraction = 0.75;
  double shareGuardFraction = 0.4;

CommandLine cmd;
  cmd.AddValue ("numNodes", "节点数量", numNodes);
  cmd.AddValue ("areaSide", "正方形区域边长 (m)", areaSide);
  cmd.AddValue ("simTime", "仿真时长 (s)", simTime);
  cmd.AddValue ("packetSize", "UDP 数据包字节数", packetSize);
  cmd.AddValue ("offeredLoadKbps", "源端负载 (kbps)", offeredLoadKbps);
  cmd.AddValue ("sourceNode", "源节点 ID", sourceNode);
  cmd.AddValue ("sinkNode", "宿节点 ID", sinkNode);
  cmd.AddValue ("minInitialEnergy", "节点初始能量下界 (J)", minInitialEnergy);
  cmd.AddValue ("maxInitialEnergy", "节点初始能量上界 (J)", maxInitialEnergy);
  cmd.AddValue ("samplePeriod", "能量监控周期 (s)", samplePeriod);
  cmd.AddValue ("predictionWindow", "预测失效窗口 (s)", predictionWindow);
  cmd.AddValue ("softEnergyLimit", "柔性失效阈值 (J)", softEnergyLimit);
  cmd.AddValue ("scoreThreshold", "节点参与阈值 (0-1)", scoreThreshold);
  cmd.AddValue ("minSpeed", "随机游走速度下界 (m/s)", minSpeed);
  cmd.AddValue ("maxSpeed", "随机游走速度上界 (m/s)", maxSpeed);
  cmd.AddValue ("pauseTime", "停顿时间 (s)", pauseTime);
  cmd.AddValue ("enablePcap", "是否输出 PCAP", enablePcap);
  cmd.AddValue ("TxPowerMin", "自适应 TxPower 最小值 (dBm)", minTxPowerDbm);
  cmd.AddValue ("TxPowerMax", "自适应 TxPower 最大值 (dBm)", maxTxPowerDbm);
  cmd.AddValue ("seed", "随机种子", runSeed);
  cmd.AddValue ("nodeLogPath", "节点指标输出 CSV", nodeLogPath);
  cmd.AddValue ("shareInterval", "能量共享周期 (s)", shareInterval);
  cmd.AddValue ("shareRadius", "能量共享最大距离 (m)", shareRadius);
  cmd.AddValue ("shareMaxJ", "单次共享能量上限 (J)", shareMaxJ);
  cmd.AddValue ("shareLowFraction", "判定为需要援助的能量占比", shareLowFraction);
  cmd.AddValue ("shareHighFraction", "判定为富余节点的能量占比", shareHighFraction);
  cmd.AddValue ("shareGuardFraction", "捐献节点保留的最小能量占比", shareGuardFraction);
  cmd.Parse (argc, argv);



  if (numNodes < 3)
    {
      NS_LOG_UNCOND ("需要至少 3 个节点");
      return 1;
    }
  if (sourceNode >= numNodes || sinkNode >= numNodes || sourceNode == sinkNode)
    {
      NS_LOG_UNCOND ("源宿节点编号非法");
      return 1;
    }

  SeedManager::SetSeed (runSeed);

  NodeContainer nodes;
  nodes.Create (numNodes);

  WifiHelper wifi;
  wifi.SetStandard (WIFI_PHY_STANDARD_80211g);
  wifi.SetRemoteStationManager ("ns3::MinstrelWifiManager");

  YansWifiChannelHelper channel = YansWifiChannelHelper::Default ();
  YansWifiPhyHelper phy = YansWifiPhyHelper::Default ();
  phy.SetChannel (channel.Create ());
  phy.Set ("TxPowerStart", DoubleValue (maxTxPowerDbm));
  phy.Set ("TxPowerEnd", DoubleValue (maxTxPowerDbm));
  phy.Set ("RxGain", DoubleValue (-40.0));

  WifiMacHelper mac;
  mac.SetType ("ns3::AdhocWifiMac");

  NetDeviceContainer devices = wifi.Install (phy, mac, nodes);

  Ptr<RandomRectanglePositionAllocator> positionAlloc =
    CreateObject<RandomRectanglePositionAllocator> ();
  Ptr<UniformRandomVariable> xRv = CreateObject<UniformRandomVariable> ();
  xRv->SetAttribute ("Min", DoubleValue (0.0));
  xRv->SetAttribute ("Max", DoubleValue (areaSide));
  Ptr<UniformRandomVariable> yRv = CreateObject<UniformRandomVariable> ();
  yRv->SetAttribute ("Min", DoubleValue (0.0));
  yRv->SetAttribute ("Max", DoubleValue (areaSide));
  positionAlloc->SetX (xRv);
  positionAlloc->SetY (yRv);

  MobilityHelper mobility;
  mobility.SetPositionAllocator (positionAlloc);
  std::ostringstream speedStr;
  speedStr << "ns3::UniformRandomVariable[Min=" << minSpeed << "|Max=" << maxSpeed
           << "]";
  std::ostringstream pauseStr;
  pauseStr << "ns3::ConstantRandomVariable[Constant=" << pauseTime << "]";
  mobility.SetMobilityModel ("ns3::RandomWaypointMobilityModel",
                             "Speed", StringValue (speedStr.str ()),
                             "Pause", StringValue (pauseStr.str ()),
                             "PositionAllocator", PointerValue (positionAlloc));
  mobility.Install (nodes);

  AomdvHelper aomdv;
  aomdv.Set ("ActiveRouteTimeout", TimeValue (Seconds (40)));
  aomdv.Set ("HelloInterval", TimeValue (Seconds (1)));
  Ipv4ListRoutingHelper list;
  list.Add (aomdv, 10);

  InternetStackHelper internet;
  internet.SetRoutingHelper (list);
  internet.Install (nodes);

  Ipv4AddressHelper ipv4;
  ipv4.SetBase ("10.1.0.0", "255.255.0.0");
  Ipv4InterfaceContainer interfaces = ipv4.Assign (devices);

  Ptr<UniformRandomVariable> energyRv = CreateObject<UniformRandomVariable> ();
  std::vector<Ptr<LiIonEnergySource>> energySources;
  std::vector<double> initialEnergy;
  energySources.reserve (numNodes);
  initialEnergy.reserve (numNodes);

  LiIonEnergySourceHelper energyHelper;
  energyHelper.Set ("PeriodicEnergyUpdateInterval",
                    TimeValue (Seconds (samplePeriod / 2.0)));
  WifiRadioEnergyModelHelper radioEnergy;
  // 适当降低电流参数，减慢能量消耗速度，降低进入 OFF 状态的概率
  radioEnergy.Set ("TxCurrentA", DoubleValue (0.010));
  radioEnergy.Set ("RxCurrentA", DoubleValue (0.012));

  for (uint32_t idx = 0; idx < numNodes; ++idx)
    {
      double initEnergy =
        energyRv->GetValue (minInitialEnergy, maxInitialEnergy);
      energyHelper.Set ("LiIonEnergySourceInitialEnergyJ",
                        DoubleValue (initEnergy));
      EnergySourceContainer sourceContainer =
        energyHelper.Install (nodes.Get (idx));
      Ptr<LiIonEnergySource> source =
        DynamicCast<LiIonEnergySource> (sourceContainer.Get (0));
      energySources.push_back (source);
      initialEnergy.push_back (initEnergy);
      radioEnergy.Install (devices.Get (idx), sourceContainer);
    }

  std::vector<Ptr<WifiPhy>> phyList;
  phyList.reserve (devices.GetN ());
  for (uint32_t idx = 0; idx < devices.GetN (); ++idx)
    {
      Ptr<WifiNetDevice> wifiDevice = DynamicCast<WifiNetDevice> (devices.Get (idx));
      phyList.push_back (wifiDevice ? wifiDevice->GetPhy () : nullptr);
    }

  uint16_t port = 5000;
  UdpServerHelper server (port);
  ApplicationContainer serverApp = server.Install (nodes.Get (sinkNode));
  serverApp.Start (Seconds (1.0));
  serverApp.Stop (Seconds (simTime));

  UdpClientHelper client (interfaces.GetAddress (sinkNode), port);
  client.SetAttribute ("PacketSize", UintegerValue (packetSize));
  client.SetAttribute ("MaxPackets", UintegerValue (std::numeric_limits<uint32_t>::max ()));
  double interval =
    std::max (packetSize * 8.0 / (offeredLoadKbps * 1000.0), 0.002);
  client.SetAttribute ("Interval", TimeValue (Seconds (interval)));
  ApplicationContainer clientApp = client.Install (nodes.Get (sourceNode));
  clientApp.Start (Seconds (5.0));
  clientApp.Stop (Seconds (simTime - 1));

  if (enablePcap)
    {
      phy.EnablePcapAll ("clea-aodv-energy");
    }

  std::map<uint32_t, Ptr<aomdv::RoutingProtocol>> routingMap;
  for (uint32_t idx = 0; idx < nodes.GetN (); ++idx)
    {
      Ptr<aomdv::RoutingProtocol> proto = GetAomdv (nodes.Get (idx));
      if (proto)
        {
          routingMap[nodes.Get (idx)->GetId ()] = proto;
        }
    }

  double maxDistance = std::sqrt (2.0) * areaSide;
  auto controller = std::make_shared<EnergyAwareController> (
    nodes, energySources, routingMap, phyList, Seconds (samplePeriod),
    Seconds (predictionWindow), softEnergyLimit, scoreThreshold,
    maxInitialEnergy, maxSpeed, maxDistance, minTxPowerDbm, maxTxPowerDbm,
    nodeLogPath);
  controller->Start (Seconds (2.0));

  auto sharingManager = std::make_shared<EnergySharingManager> (
    nodes, energySources, Seconds (shareInterval), shareRadius, shareMaxJ,
    shareLowFraction, shareHighFraction, shareGuardFraction);
  sharingManager->Start (Seconds (shareInterval));

  FlowMonitorHelper flowHelper;
  Ptr<FlowMonitor> monitor = flowHelper.InstallAll ();

  Simulator::Stop (Seconds (simTime));
  AnimationInterface anim ("clea-mertic.xml");
  Simulator::Run ();

  monitor->CheckForLostPackets ();
  double totalRxBits = 0.0;
  double totalDelay = 0.0;
  uint32_t rxPackets = 0;
  for (auto const &stats : monitor->GetFlowStats ())
    {
      totalRxBits += stats.second.rxBytes * 8.0;
      totalDelay += stats.second.delaySum.GetSeconds ();
      rxPackets += stats.second.rxPackets;
    }
  double avgThroughputKbps = (totalRxBits / simTime) / 1000.0;
  double avgDelayMs = rxPackets > 0 ? (totalDelay / rxPackets) * 1000.0 : 0.0;

  double totalInitial = 0.0;
  double totalRemaining = 0.0;
  double minRemaining = std::numeric_limits<double>::max ();
  for (uint32_t idx = 0; idx < energySources.size (); ++idx)
    {
      totalInitial += initialEnergy[idx];
      double rem = energySources[idx]->GetRemainingEnergy ();
      totalRemaining += rem;
      minRemaining = std::min (minRemaining, rem);
    }

  std::ofstream summary ("clea-summary.txt", std::ios::out);
  summary << "TotalInitialEnergyJ," << totalInitial << "\n";
  summary << "TotalRemainingEnergyJ," << totalRemaining << "\n";
  summary << "MinRemainingEnergyJ," << minRemaining << "\n";
  summary << "AvgThroughputKbps," << avgThroughputKbps << "\n";
  summary << "AvgDelayMs," << avgDelayMs << "\n";
  summary << "ReceivedPackets," << rxPackets << "\n";
  summary.close ();

  NS_LOG_UNCOND ("CLEA-AODV 仿真结束");
  NS_LOG_UNCOND ("平均吞吐量 Average throughput(kbps): " << avgThroughputKbps);
  NS_LOG_UNCOND ("平均端到端时延 Average End-to-End Delay (ms): " << avgDelayMs);
  NS_LOG_UNCOND ("剩余能量最小值 Minimum remaining energy (J): " << minRemaining);

  Simulator::Destroy ();
  return 0;
  
}

