// Planejador de tarefas da Prova 04 com arvore de comportamentos (BehaviorTree.CPP v3).
//
// O no ROS "mission_bt" carrega behavior_trees/mission.xml e registra os nos
// customizados abaixo. Toda a comunicacao com o avaliador (servicos Trigger,
// topicos /challenge04/commands e /challenge04/events) e com o Nav2
// (acao navigate_to_pose) fica centralizada em MissionContext, que e
// compartilhado por todos os nos da arvore.
//
// Planejamento: dado o conjunto de tarefas pendentes e suas dependencias,
// calcula por programacao dinamica (bitmask) a sequencia de menor distancia
// euclidiana a partir da pose atual do robo (estimada pelo AMCL), o mesmo
// criterio usado pelo avaliador para medir a eficiencia da rota.

#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <behaviortree_cpp_v3/bt_factory.h>
#include <behaviortree_cpp_v3/loggers/bt_zmq_publisher.h>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <lifecycle_msgs/srv/get_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <ament_index_cpp/get_package_share_directory.hpp>

using json = nlohmann::json;
using namespace std::chrono_literals;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;
using Trigger = std_srvs::srv::Trigger;

// ---------------------------------------------------------------------------
// Estado compartilhado
// ---------------------------------------------------------------------------
struct Task
{
  std::string id, type, item, station;
  std::vector<std::string> deps;
};

struct Station
{
  double x{0.0}, y{0.0};
};

class MissionContext
{
public:
  explicit MissionContext(rclcpp::Node::SharedPtr n)
  : node(n), tf_buffer(n->get_clock()), tf_listener(tf_buffer)
  {
    cmd_pub = node->create_publisher<std_msgs::msg::String>("/challenge04/commands", 10);
    events_sub = node->create_subscription<std_msgs::msg::String>(
      "/challenge04/events", 50,
      [this](std_msgs::msg::String::SharedPtr msg) {onEvent(msg->data);});
    start_client = node->create_client<Trigger>("/challenge04/start");
    get_task_client = node->create_client<Trigger>("/challenge04/get_task");
    nav_client = rclcpp_action::create_client<NavigateToPose>(node, "navigate_to_pose");
    nav_state_client = node->create_client<lifecycle_msgs::srv::GetState>("/bt_navigator/get_state");
    // Costmap global (transient local, como publicado pelo Nav2)
    costmap_sub = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/global_costmap/costmap", rclcpp::QoS(1).transient_local().reliable(),
      [this](nav_msgs::msg::OccupancyGrid::SharedPtr m) {costmap = m;});
  }

  // Custo (0..100) do costmap global em (x, y) no frame map; -1 se desconhecido.
  // 100 = letal, ~99 = raio inscrito; acima de ~50 o contorno do robo pode
  // encostar em algo ao girar.
  int costAt(double x, double y) const
  {
    if (!costmap) {return -1;}
    const auto & i = costmap->info;
    int cx = static_cast<int>((x - i.origin.position.x) / i.resolution);
    int cy = static_cast<int>((y - i.origin.position.y) / i.resolution);
    if (cx < 0 || cy < 0 || cx >= static_cast<int>(i.width) || cy >= static_cast<int>(i.height)) {
      return -1;
    }
    return costmap->data[cy * i.width + cx];
  }

  rclcpp::Logger log() const {return node->get_logger();}

  // Publica um comando JSON para o avaliador
  void sendCommand(const json & cmd)
  {
    std_msgs::msg::String msg;
    msg.data = cmd.dump();
    cmd_pub->publish(msg);
    RCLCPP_INFO(log(), "[CMD] %s", msg.data.c_str());
  }

  // Pose do robo no frame map (estimativa AMCL via TF). map == world porque o
  // robo nasce em HOME com yaw 0 e o mapa foi construido a partir dessa pose.
  bool robotPose(double & x, double & y, double & yaw)
  {
    try {
      auto t = tf_buffer.lookupTransform("map", "base_footprint", tf2::TimePointZero);
      x = t.transform.translation.x;
      y = t.transform.translation.y;
      const auto & q = t.transform.rotation;
      yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  // Interpreta a resposta JSON de /challenge04/get_task
  void loadMission(const std::string & text)
  {
    json m = json::parse(text);
    stations.clear();
    for (auto & [name, s] : m["stations"].items()) {
      stations[name] = Station{s["x"].get<double>(), s["y"].get<double>()};
    }
    tasks.clear();
    for (auto & t : m["tasks"]) {
      Task task;
      task.id = t["id"];
      task.type = t["type"];
      task.item = t["item"].is_null() ? "" : t["item"].get<std::string>();
      task.station = t["station"];
      for (auto & d : t["depends_on"]) {task.deps.push_back(d);}
      tasks[task.id] = task;
    }
    completed.clear();
    for (auto & c : m["completed_tasks"]) {completed.insert(c.get<std::string>());}
    blocked.clear();
    for (auto & b : m["blocked_stations"]) {blocked.insert(b.get<std::string>());}
    dynamic_phase = m.value("phase", "INITIAL") == "DYNAMIC";
  }

  // Sequencia otima (menor soma de distancias euclidianas) das tarefas
  // pendentes respeitando dependencias. DP sobre subconjuntos: O(2^n * n^2),
  // n <= 7 tarefas aqui.
  std::vector<std::string> computePlan(double x0, double y0)
  {
    std::vector<std::string> ids;
    for (auto & [id, t] : tasks) {
      if (!completed.count(id)) {ids.push_back(id);}
    }
    const int n = static_cast<int>(ids.size());
    if (n == 0) {return {};}
    const int full = (1 << n) - 1;
    const double INF = std::numeric_limits<double>::infinity();
    // cost[mask][last]: menor custo visitando 'mask' terminando em 'last'
    std::vector<std::vector<double>> cost(1 << n, std::vector<double>(n, INF));
    std::vector<std::vector<int>> parent(1 << n, std::vector<int>(n, -1));

    auto pos = [&](int i) {return stations[tasks[ids[i]].station];};
    auto ready = [&](int i, int mask) {
        for (auto & d : tasks[ids[i]].deps) {
          if (completed.count(d)) {continue;}
          bool in_mask = false;
          for (int j = 0; j < n; ++j) {
            if (ids[j] == d && (mask & (1 << j))) {in_mask = true;}
          }
          if (!in_mask) {return false;}
        }
        return true;
      };

    for (int i = 0; i < n; ++i) {
      if (ready(i, 0)) {cost[1 << i][i] = std::hypot(pos(i).x - x0, pos(i).y - y0);}
    }
    for (int mask = 1; mask <= full; ++mask) {
      for (int last = 0; last < n; ++last) {
        if (!(mask & (1 << last)) || cost[mask][last] == INF) {continue;}
        for (int nxt = 0; nxt < n; ++nxt) {
          if (mask & (1 << nxt) || !ready(nxt, mask)) {continue;}
          double c = cost[mask][last] + std::hypot(pos(nxt).x - pos(last).x, pos(nxt).y - pos(last).y);
          int nm = mask | (1 << nxt);
          if (c < cost[nm][nxt]) {
            cost[nm][nxt] = c;
            parent[nm][nxt] = last;
          }
        }
      }
    }
    int best = -1;
    double best_cost = INF;
    for (int i = 0; i < n; ++i) {
      if (cost[full][i] < best_cost) {best_cost = cost[full][i]; best = i;}
    }
    std::vector<std::string> order;
    int mask = full;
    while (best >= 0) {
      order.insert(order.begin(), ids[best]);
      int p = parent[mask][best];
      mask &= ~(1 << best);
      best = p;
    }
    RCLCPP_INFO(log(), "[PLANO] custo estimado %.2f m", best_cost);
    return order;
  }

  // Eventos do avaliador -> flags consultadas pelos nos da arvore
  void onEvent(const std::string & text)
  {
    json e;
    try {
      e = json::parse(text);
    } catch (...) {
      return;
    }
    const std::string ev = e.value("event", "");
    if (ev == "ARRIVED") {
      arrived_station = e.value("station", "");
      ++arrived_seq;
      RCLCPP_INFO(log(), "[EVENTO] ARRIVED em %s (%.2f m)", arrived_station.c_str(),
        e.value("distance_m", 0.0));
    } else if (ev == "TASK_COMPLETED") {
      std::string id = e.value("task_id", "");
      completed.insert(id);
      task_result[id] = "OK";
      RCLCPP_INFO(log(), "[EVENTO] tarefa %s concluida (%s)", id.c_str(), e.value("type", "").c_str());
    } else if (ev == "TASK_REJECTED") {
      std::string id = e.value("task_id", "");
      std::string reason = e.value("reason", "");
      task_result[id] = reason == "already_completed" ? "OK" : "REJ:" + reason;
      RCLCPP_WARN(log(), "[EVENTO] tarefa %s rejeitada: %s", id.c_str(), reason.c_str());
    } else if (ev == "DYNAMIC_CHANGE") {
      std::string b = e.value("blocked_station", "");
      blocked.insert(b);
      replan_needed = true;
      RCLCPP_WARN(log(), "[EVENTO] DYNAMIC_CHANGE: %s bloqueada -> replanejar", b.c_str());
    } else if (ev == "PLAN_ACCEPTED" || ev == "PLAN_INVALID") {
      plan_status = ev;
      ++plan_seq;
    } else if (ev == "REPLAN_ACKNOWLEDGED" || ev == "REPLAN_ACK_REJECTED") {
      ack_status = ev;
      ++ack_seq;
    } else if (ev == "NAVIGATION_REJECTED") {
      RCLCPP_WARN(log(), "[EVENTO] navegacao rejeitada: %s", text.c_str());
      ++nav_rejected_seq;
    } else if (ev == "FINISHED") {
      finished = true;
      RCLCPP_INFO(log(), "[EVENTO] FINISHED: %s", e.value("reason", "").c_str());
      if (e.contains("score")) {
        RCLCPP_INFO(log(), "[PONTUACAO] %.2f / %.1f  componentes=%s",
          e["score"].value("total", 0.0), e["score"].value("maximum", 30.0),
          e["score"]["components"].dump().c_str());
      }
    }
  }

  rclcpp::Node::SharedPtr node;
  tf2_ros::Buffer tf_buffer;
  tf2_ros::TransformListener tf_listener;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cmd_pub;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr events_sub;
  rclcpp::Client<Trigger>::SharedPtr start_client, get_task_client;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client;
  rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr nav_state_client;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub;
  nav_msgs::msg::OccupancyGrid::SharedPtr costmap;

  std::map<std::string, Station> stations;
  std::map<std::string, Task> tasks;
  std::set<std::string> completed, blocked;
  std::vector<std::string> plan;
  std::map<std::string, std::string> task_result;
  std::string arrived_station, plan_status, ack_status;
  long arrived_seq{0}, plan_seq{0}, ack_seq{0}, nav_rejected_seq{0};
  bool dynamic_phase{false}, replan_needed{false}, finished{false};
  double arrival_tolerance{0.65};
};
using Ctx = std::shared_ptr<MissionContext>;

// Classe base para nos que precisam do contexto
template<class Base>
class CtxNode : public Base
{
public:
  CtxNode(const std::string & name, const BT::NodeConfiguration & cfg, Ctx ctx)
  : Base(name, cfg), ctx_(std::move(ctx)) {}

protected:
  Ctx ctx_;
  rclcpp::Time now() {return ctx_->node->now();}
  double since(const rclcpp::Time & t) {return (now() - t).seconds();}
};

// ---------------------------------------------------------------------------
// Nos da arvore
// ---------------------------------------------------------------------------

// Espera avaliador, Nav2 e localizacao (TF map->base_footprint) ficarem prontos.
class WaitForSystem : public CtxNode<BT::StatefulActionNode>
{
public:
  using CtxNode::CtxNode;
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override {last_log_ = now(); return BT::NodeStatus::RUNNING;}
  BT::NodeStatus onRunning() override
  {
    double x, y, yaw;
    bool svc = ctx_->start_client->service_is_ready() && ctx_->get_task_client->service_is_ready();
    // O servidor de acao existe antes do Nav2 ficar ATIVO (ciclo de vida) e
    // recusa objetivos ate la; por isso consultamos o estado do bt_navigator,
    // assim o cronometro da prova so comeca com o Nav2 pronto.
    if (!nav_active_ && ctx_->nav_state_client->service_is_ready()) {
      if (state_future_.valid() && state_future_.wait_for(0s) == std::future_status::ready) {
        nav_active_ = state_future_.get()->current_state.id ==
          lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
        state_future_ = {};
      } else if (!state_future_.valid()) {
        state_future_ = ctx_->nav_state_client->async_send_request(
          std::make_shared<lifecycle_msgs::srv::GetState::Request>()).future.share();
      }
    }
    bool nav = nav_active_ && ctx_->nav_client->action_server_is_ready();
    bool loc = ctx_->robotPose(x, y, yaw);
    if (svc && nav && loc) {
      RCLCPP_INFO(ctx_->log(), "[BT] sistema pronto; pose inicial (%.2f, %.2f)", x, y);
      return BT::NodeStatus::SUCCESS;
    }
    if (since(last_log_) > 5.0) {
      last_log_ = now();
      RCLCPP_INFO(ctx_->log(), "[BT] aguardando: avaliador=%d nav2=%d localizacao=%d", svc, nav, loc);
    }
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override {}

private:
  rclcpp::Time last_log_;
  bool nav_active_{false};
  std::shared_future<lifecycle_msgs::srv::GetState::Response::SharedPtr> state_future_;
};

// Chama /challenge04/start (repete ate o avaliador aceitar).
class StartChallenge : public CtxNode<BT::StatefulActionNode>
{
public:
  using CtxNode::CtxNode;
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override {send(); return BT::NodeStatus::RUNNING;}
  BT::NodeStatus onRunning() override
  {
    if (future_.valid() && future_.wait_for(0s) == std::future_status::ready) {
      auto res = future_.get();
      if (res->success) {
        RCLCPP_INFO(ctx_->log(), "[BT] prova iniciada: %s", res->message.c_str());
        return BT::NodeStatus::SUCCESS;
      }
      RCLCPP_WARN(ctx_->log(), "[BT] start recusado: %s", res->message.c_str());
      sent_ = now();
    }
    if (!future_.valid() && since(sent_) > 1.0) {send();}
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override {}

private:
  void send()
  {
    future_ = ctx_->start_client->async_send_request(std::make_shared<Trigger::Request>()).future.share();
    sent_ = now();
  }
  std::shared_future<Trigger::Response::SharedPtr> future_;
  rclcpp::Time sent_;
};

// Consulta a missao, calcula a sequencia otima e envia submit_plan.
// Na fase dinamica tambem envia replan_ack apos o plano ser aceito.
class PlanMission : public CtxNode<BT::StatefulActionNode>
{
public:
  using CtxNode::CtxNode;
  static BT::PortsList providedPorts() {return {};}

  BT::NodeStatus onStart() override
  {
    ctx_->replan_needed = false;
    request();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    switch (state_) {
      case State::QUERY:
        if (future_.wait_for(0s) != std::future_status::ready) {
          if (since(t_) > 3.0) {request();}
          return BT::NodeStatus::RUNNING;
        }
        {
          auto res = future_.get();
          ctx_->loadMission(res->message);
          double x = 0, y = 0, yaw = 0;
          ctx_->robotPose(x, y, yaw);
          ctx_->plan = ctx_->computePlan(x, y);
          std::string txt;
          for (auto & id : ctx_->plan) {
            txt += id + "@" + ctx_->tasks[id].station + " ";
          }
          RCLCPP_INFO(ctx_->log(), "[PLANO] fase %s, saindo de (%.2f, %.2f): %s",
            ctx_->dynamic_phase ? "DINAMICA" : "INICIAL", x, y, txt.c_str());
          submit();
        }
        return BT::NodeStatus::RUNNING;

      case State::WAIT_PLAN:
        if (ctx_->plan_seq > plan_seq0_) {
          if (ctx_->plan_status != "PLAN_ACCEPTED") {
            RCLCPP_ERROR(ctx_->log(), "[PLANO] rejeitado pelo avaliador; consultando de novo");
            request();
            return BT::NodeStatus::RUNNING;
          }
          RCLCPP_INFO(ctx_->log(), "[PLANO] aceito");
          if (!ctx_->dynamic_phase) {return BT::NodeStatus::SUCCESS;}
          ack();
          return BT::NodeStatus::RUNNING;
        }
        if (since(t_) > 3.0) {submit();}
        return BT::NodeStatus::RUNNING;

      case State::WAIT_ACK:
        if (ctx_->ack_seq > ack_seq0_) {
          RCLCPP_INFO(ctx_->log(), "[PLANO] replanejamento confirmado: %s", ctx_->ack_status.c_str());
          return BT::NodeStatus::SUCCESS;
        }
        if (since(t_) > 3.0) {ack();}
        return BT::NodeStatus::RUNNING;
    }
    return BT::NodeStatus::FAILURE;
  }
  void onHalted() override {}

private:
  enum class State { QUERY, WAIT_PLAN, WAIT_ACK };

  void request()
  {
    state_ = State::QUERY;
    future_ = ctx_->get_task_client->async_send_request(std::make_shared<Trigger::Request>()).future.share();
    t_ = now();
  }
  void submit()
  {
    state_ = State::WAIT_PLAN;
    plan_seq0_ = ctx_->plan_seq;
    ctx_->sendCommand({{"action", "submit_plan"}, {"task_order", ctx_->plan}});
    t_ = now();
  }
  void ack()
  {
    state_ = State::WAIT_ACK;
    ack_seq0_ = ctx_->ack_seq;
    std::string reason = "plano refeito; bloqueadas:";
    for (auto & b : ctx_->blocked) {reason += " " + b;}
    ctx_->sendCommand({{"action", "replan_ack"}, {"reason", reason}});
    t_ = now();
  }

  State state_{State::QUERY};
  std::shared_future<Trigger::Response::SharedPtr> future_;
  rclcpp::Time t_;
  long plan_seq0_{0}, ack_seq0_{0};
};

class IsMissionFinished : public CtxNode<BT::ConditionNode>
{
public:
  using CtxNode::CtxNode;
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override
  {
    return ctx_->finished ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

class IsReplanNeeded : public CtxNode<BT::ConditionNode>
{
public:
  using CtxNode::CtxNode;
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override
  {
    return ctx_->replan_needed ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

// Primeira tarefa do plano ainda nao concluida e com dependencias satisfeitas.
class GetNextTask : public CtxNode<BT::SyncActionNode>
{
public:
  using CtxNode::CtxNode;
  static BT::PortsList providedPorts()
  {
    return {BT::OutputPort<std::string>("task_id"), BT::OutputPort<std::string>("station"),
      BT::OutputPort<double>("x"), BT::OutputPort<double>("y")};
  }
  BT::NodeStatus tick() override
  {
    for (auto & id : ctx_->plan) {
      if (ctx_->completed.count(id)) {continue;}
      const Task & t = ctx_->tasks[id];
      bool deps_ok = true;
      for (auto & d : t.deps) {deps_ok &= ctx_->completed.count(d) > 0;}
      if (!deps_ok || ctx_->blocked.count(t.station)) {continue;}
      const Station & s = ctx_->stations[t.station];
      setOutput("task_id", id);
      setOutput("station", t.station);
      setOutput("x", s.x);
      setOutput("y", s.y);
      if (id != last_) {
        RCLCPP_INFO(ctx_->log(), "[BT] proxima tarefa %s: %s %s em %s (%.2f, %.2f)",
          id.c_str(), t.type.c_str(), t.item.c_str(), t.station.c_str(), s.x, s.y);
        last_ = id;
      }
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::FAILURE;
  }

private:
  std::string last_;
};

// Envia "navigate" ao avaliador e um objetivo NavigateToPose ao Nav2.
// Sucesso quando o avaliador confirma ARRIVED (pose verdadeira dentro da
// tolerancia); a meta do Nav2 e cancelada nesse instante para ganhar tempo.
class NavigateToStation : public CtxNode<BT::StatefulActionNode>
{
public:
  using CtxNode::CtxNode;
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("station"), BT::InputPort<double>("x"),
      BT::InputPort<double>("y")};
  }

  BT::NodeStatus onStart() override
  {
    if (!getInput("station", station_) || !getInput("x", gx_) || !getInput("y", gy_)) {
      return BT::NodeStatus::FAILURE;
    }
    // Nunca pedir navegacao para estacao bloqueada (penaliza o replanejamento)
    if (ctx_->blocked.count(station_) || ctx_->replan_needed) {
      return BT::NodeStatus::FAILURE;
    }
    arrived_seq0_ = ctx_->arrived_seq;
    rejected_seq0_ = ctx_->nav_rejected_seq;
    ctx_->sendCommand({{"action", "navigate"}, {"station", station_}});
    start_ = now();
    nav_done_at_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    goal_handle_.reset();
    nav_finished_ = false;
    logged_tight_ = false;
    sendGoal();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    if (ctx_->arrived_seq > arrived_seq0_ && ctx_->arrived_station == station_) {
      // O avaliador ja confirmou a chegada (a confirmacao nao se perde se o
      // robo continuar andando). So paramos aqui se o robo estiver em area
      // livre do costmap: parar colado numa quina de estante deixa o robo sem
      // espaco para girar ate o proximo destino. Perto de obstaculos ele segue
      // ate o objetivo do Nav2, onde ha espaco para manobrar.
      double x = 0, y = 0, yaw = 0;
      ctx_->robotPose(x, y, yaw);
      const int cost = ctx_->costAt(x, y);
      if (cost < kFreeCost || nav_finished_) {
        if (!nav_finished_) {cancel();}
        return BT::NodeStatus::SUCCESS;
      }
      if (!logged_tight_) {
        RCLCPP_INFO(ctx_->log(), "[NAV] ARRIVED em %s perto de obstaculo (custo %d); seguindo ate o objetivo",
          station_.c_str(), cost);
        logged_tight_ = true;
      }
      return BT::NodeStatus::RUNNING;
    }
    if (ctx_->nav_rejected_seq > rejected_seq0_) {
      cancel();
      return BT::NodeStatus::FAILURE;
    }
    if (nav_finished_) {
      // Nav2 terminou mas o avaliador ainda nao confirmou: aguarda ate 3 s
      if (nav_done_at_.nanoseconds() == 0) {nav_done_at_ = now();}
      if (since(nav_done_at_) > 3.0) {
        RCLCPP_WARN(ctx_->log(), "[NAV] Nav2 terminou (%s) sem ARRIVED em %s; nova tentativa",
          nav_ok_ ? "sucesso" : "falha", station_.c_str());
        return BT::NodeStatus::FAILURE;
      }
    }
    if (since(start_) > 90.0) {
      RCLCPP_WARN(ctx_->log(), "[NAV] tempo esgotado indo para %s", station_.c_str());
      cancel();
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override {cancel();}

private:
  void sendGoal()
  {
    double x = 0, y = 0, yaw = 0;
    ctx_->robotPose(x, y, yaw);
    // Orientacao final = direcao de chegada (evita giro desnecessario no fim)
    double goal_yaw = std::atan2(gy_ - y, gx_ - x);
    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = gx_;
    goal.pose.pose.position.y = gy_;
    goal.pose.pose.orientation.z = std::sin(goal_yaw / 2);
    goal.pose.pose.orientation.w = std::cos(goal_yaw / 2);

    auto opts = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    const long my_goal = ++goal_counter_;
    opts.goal_response_callback = [this, my_goal](GoalHandleNav::SharedPtr gh) {
        if (my_goal != goal_counter_) {return;}
        if (!gh) {
          RCLCPP_WARN(ctx_->log(), "[NAV] objetivo recusado pelo Nav2");
          nav_finished_ = true;
          nav_ok_ = false;
        }
        goal_handle_ = gh;
      };
    opts.result_callback = [this, my_goal](const GoalHandleNav::WrappedResult & r) {
        if (my_goal != goal_counter_) {return;}
        nav_finished_ = true;
        nav_ok_ = r.code == rclcpp_action::ResultCode::SUCCEEDED;
      };
    ctx_->nav_client->async_send_goal(goal, opts);
    RCLCPP_INFO(ctx_->log(), "[NAV] indo para %s (%.2f, %.2f)", station_.c_str(), gx_, gy_);
  }

  void cancel()
  {
    ++goal_counter_;  // ignora callbacks do objetivo antigo
    if (goal_handle_) {
      ctx_->nav_client->async_cancel_goal(goal_handle_);
      goal_handle_.reset();
    }
  }

  std::string station_;
  double gx_{0}, gy_{0};
  long arrived_seq0_{0}, rejected_seq0_{0}, goal_counter_{0};
  rclcpp::Time start_, nav_done_at_;
  GoalHandleNav::SharedPtr goal_handle_;
  bool nav_finished_{false}, nav_ok_{false}, logged_tight_{false};
  // Custo abaixo do qual o robo pode parar e girar com folga
  static constexpr int kFreeCost = 40;
};

// Envia "complete" e espera TASK_COMPLETED (ou rejeicao) do avaliador.
class CompleteTask : public CtxNode<BT::StatefulActionNode>
{
public:
  using CtxNode::CtxNode;
  static BT::PortsList providedPorts() {return {BT::InputPort<std::string>("task_id")};}

  BT::NodeStatus onStart() override
  {
    if (!getInput("task_id", id_)) {return BT::NodeStatus::FAILURE;}
    ctx_->task_result.erase(id_);
    send();
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override
  {
    auto it = ctx_->task_result.find(id_);
    if (it != ctx_->task_result.end()) {
      return it->second == "OK" ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }
    if (since(t_) > 2.0) {
      if (++tries_ > 3) {return BT::NodeStatus::FAILURE;}
      send();
    }
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override {}

private:
  void send()
  {
    ctx_->sendCommand({{"action", "complete"}, {"task_id", id_}});
    t_ = now();
  }
  std::string id_;
  rclcpp::Time t_;
  int tries_{0};
};

// Fica RUNNING enquanto nao ha tarefa liberada (ex.: aguardando o evento dinamico).
class WaitForEvent : public CtxNode<BT::StatefulActionNode>
{
public:
  using CtxNode::CtxNode;
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override
  {
    RCLCPP_INFO(ctx_->log(), "[BT] sem tarefas liberadas; aguardando eventos do avaliador");
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override {return BT::NodeStatus::RUNNING;}
  void onHalted() override {}
};

// ---------------------------------------------------------------------------
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("mission_bt");
  std::string default_tree;
  try {
    default_tree = ament_index_cpp::get_package_share_directory("warehouse_mission") +
      "/behavior_trees/mission.xml";
  } catch (...) {
  }
  const std::string tree_file = node->declare_parameter("tree_file", default_tree);
  const bool groot = node->declare_parameter("groot_monitoring", true);

  auto ctx = std::make_shared<MissionContext>(node);

  BT::BehaviorTreeFactory factory;
  // Cada no recebe o MissionContext compartilhado pelo construtor
  #define REGISTER(T) factory.registerBuilder<T>(#T, \
    [ctx](const std::string & name, const BT::NodeConfiguration & cfg) { \
      return std::make_unique<T>(name, cfg, ctx);})
  REGISTER(WaitForSystem);
  REGISTER(StartChallenge);
  REGISTER(PlanMission);
  REGISTER(IsMissionFinished);
  REGISTER(IsReplanNeeded);
  REGISTER(GetNextTask);
  REGISTER(NavigateToStation);
  REGISTER(CompleteTask);
  REGISTER(WaitForEvent);

  auto tree = factory.createTreeFromFile(tree_file);
  std::unique_ptr<BT::PublisherZMQ> zmq;
  if (groot) {
    // Monitoramento ao vivo no Groot (portas padrao 1666/1667)
    zmq = std::make_unique<BT::PublisherZMQ>(tree);
  }
  RCLCPP_INFO(node->get_logger(), "Arvore carregada de %s", tree_file.c_str());

  BT::NodeStatus status = BT::NodeStatus::RUNNING;
  rclcpp::WallRate rate(10.0);
  while (rclcpp::ok() && status == BT::NodeStatus::RUNNING) {
    rclcpp::spin_some(node);
    status = tree.tickRoot();
    rate.sleep();
  }
  RCLCPP_INFO(node->get_logger(), "Arvore terminou com status %s", BT::toStr(status).c_str());
  // Mantem o no vivo um pouco para os ultimos logs/eventos
  auto until = std::chrono::steady_clock::now() + 2s;
  while (rclcpp::ok() && std::chrono::steady_clock::now() < until) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(100ms);
  }
  rclcpp::shutdown();
  return 0;
}
