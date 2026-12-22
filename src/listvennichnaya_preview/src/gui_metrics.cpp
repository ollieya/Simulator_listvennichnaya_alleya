#include <gazebo/gui/GuiPlugin.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/transport/transport.hh>
#include <gazebo/msgs/msgs.hh>
#include <chrono>
#include <gazebo/gui/GuiIface.hh>
#include <gazebo/rendering/UserCamera.hh>
#include <mutex>
#include <atomic>
#include <QTimer>
#include <QDir>
#include <QVBoxLayout>
#include <QJsonDocument>
#include <QJsonArray>
#include <QJsonObject>
#include <QCheckBox>
#include <QProcess>
#include <QSignalBlocker>
#include <QMessageBox>
#include <QFileInfo>
#include <QFile>
#include <QPixmap>
#include <QComboBox>
#include <QPushButton>
#include <cmath>
#include <OgreViewport.h>
#include <OgreRenderTarget.h>
#include <gazebo/rendering/Scene.hh>
#include <gazebo/rendering/Visual.hh>
#include <map>

// Render telemetry and an optional, static project-route layer.
namespace gazebo {
class CampusPreviewMetrics : public GUIPlugin {
  transport::NodePtr node_;
  transport::PublisherPtr pub_;
  event::ConnectionPtr connection_;
  using Clock=std::chrono::steady_clock;
  Clock::time_point start_=Clock::now();
  unsigned frames_=0;
  transport::SubscriberPtr capture_;
  transport::PublisherPtr captureType_;
  std::mutex mutex_;
  std::string pending_,captureFile_;
  unsigned captureFrames_=0;
  std::atomic<double> pendingHFOV_{0};
  QJsonArray lodGroups_;
  std::map<int,bool> lodStates_;
  std::map<int,bool> lodShadowStates_;
  double lodMultiplier_=1.0;
  Clock::time_point lastLOD_=Clock::now();
  transport::SubscriberPtr projection_;
  transport::PublisherPtr projectionType_;
  QJsonArray routePoints_,routeStops_;
  QCheckBox *project_=nullptr;
  QProcess *toggle_=nullptr,*presence_=nullptr;
  bool projectVisible_=false;
  std::atomic<bool> resetLOD_{false};
  void SetProjectVisible(bool visible){
    if(projectVisible_!=visible)resetLOD_=true;
    projectVisible_=visible;
    const QSignalBlocker blocker(project_);project_->setChecked(visible);
    setFixedSize(300,130);
  }
  void ToggleProject(bool visible){
    project_->setEnabled(false);
    if(presence_->state()!=QProcess::NotRunning)presence_->kill();
    toggle_->setProperty("requestedVisible",visible);
    toggle_->start("rosrun",QStringList()<<"listvennichnaya_preview"<<"preview_layers.py"<<(visible?"on":"off")<<"--layer"<<"project");
  }
 public:
  CampusPreviewMetrics() : GUIPlugin() {setFixedSize(1,1);hide();}
  void Load(sdf::ElementPtr config) override {
    if(config->HasElement("lod_data"))lodGroups_=QJsonDocument::fromJson(QByteArray::fromStdString(config->Get<std::string>("lod_data"))).array();
    if(config->HasElement("render_quality")){
      const auto quality=config->Get<std::string>("render_quality");
      lodMultiplier_=quality=="maximum"?1.6:1.0;
      const int width=config->HasElement("window_width")?config->Get<int>("window_width"):1280;
      const int height=config->HasElement("window_height")?config->Get<int>("window_height"):800;
      QTimer::singleShot(1000,this,[this,quality,width,height](){
        if(quality=="standard" && width<1920){window()->showNormal();window()->resize(width,height);}
        else window()->showMaximized();
      });
    }
    node_.reset(new transport::Node());node_->Init("listvennichnaya_preview");
    pub_=node_->Advertise<msgs::Vector3d>("~/gui_frame_metrics");
    captureType_=node_->Advertise<msgs::GzString>("~/capture_frame");
    capture_=node_->Subscribe("~/capture_frame",&CampusPreviewMetrics::Capture,this);
    projectionType_=node_->Advertise<msgs::GzString>("~/camera_hfov");
    projection_=node_->Subscribe("~/camera_hfov",&CampusPreviewMetrics::Projection,this);
    if(config->HasElement("route_data")){
      const auto data=QJsonDocument::fromJson(QByteArray::fromStdString(config->Get<std::string>("route_data"))).object();
      routePoints_=data["points"].toArray();routeStops_=data["stops"].toArray();
      if(routePoints_.size()>1 && routeStops_.size()>=2){
        setFixedSize(300,130);move(18,18);
        setStyleSheet("QWidget { background:#343434; color:#f5f5f5; font-size:13px; } QCheckBox { padding:2px; color:white; } QPushButton, QComboBox { background:#484848; color:white; } QComboBox QAbstractItemView { background:#484848; color:white; }");
        auto layout=new QVBoxLayout(this);layout->setContentsMargins(16,12,16,12);
        project_=new QCheckBox(QString::fromUtf8("Предлагаемый маршрут"),this);project_->setCursor(Qt::PointingHandCursor);layout->addWidget(project_);
        auto sensors=new QPushButton(QString::fromUtf8("Датчики"),this);
        layout->addWidget(sensors);
        auto dashboard=new QProcess(this);dashboard->setProcessChannelMode(QProcess::MergedChannels);
        connect(sensors,&QPushButton::clicked,this,[dashboard](){
          if(dashboard->state()==QProcess::NotRunning)
            dashboard->start("rosrun",QStringList()<<"listvennichnaya_preview"<<"sensor_dashboard.py");
        });
        if(config->HasElement("camera_presets")){
          auto cameras=new QComboBox(this);cameras->setMinimumHeight(28);
          cameras->addItem(QString::fromUtf8("Ракурс"),QString());
          const auto presets=QJsonDocument::fromJson(QByteArray::fromStdString(config->Get<std::string>("camera_presets"))).array();
          for(const auto &value:presets){const auto item=value.toObject();cameras->addItem(item["title"].toString(),item["id"].toString());}
          layout->addWidget(cameras);
          auto cameraProcess=new QProcess(this);cameraProcess->setProcessChannelMode(QProcess::MergedChannels);
          connect(cameras,QOverload<int>::of(&QComboBox::activated),this,[cameras,cameraProcess](int index){
            if(index>0 && cameraProcess->state()==QProcess::NotRunning){
              cameras->setEnabled(false);cameraProcess->start("rosrun",QStringList()<<"listvennichnaya_preview"<<"preview_camera.py"<<cameras->itemData(index).toString());
            }
          });
          connect(cameraProcess,QOverload<int,QProcess::ExitStatus>::of(&QProcess::finished),this,[cameras](int,QProcess::ExitStatus){cameras->setEnabled(true);});
          connect(cameraProcess,&QProcess::errorOccurred,this,[cameras](QProcess::ProcessError){cameras->setEnabled(true);});
        }
        toggle_=new QProcess(this);toggle_->setProcessChannelMode(QProcess::MergedChannels);
        connect(project_,&QCheckBox::toggled,this,&CampusPreviewMetrics::ToggleProject);
        auto toggleTimeout=new QTimer(this);toggleTimeout->setSingleShot(true);toggleTimeout->setInterval(90000);
        connect(toggleTimeout,&QTimer::timeout,toggle_,&QProcess::kill);
        connect(toggle_,&QProcess::started,toggleTimeout,QOverload<>::of(&QTimer::start));
        connect(toggle_,QOverload<int,QProcess::ExitStatus>::of(&QProcess::finished),this,[this,toggleTimeout](int code,QProcess::ExitStatus status){
          toggleTimeout->stop();
          if(status==QProcess::NormalExit && code==0)SetProjectVisible(toggle_->property("requestedVisible").toBool());
          else {SetProjectVisible(projectVisible_);QMessageBox::warning(this,QString::fromUtf8("Маршрут шаттла"),QString::fromUtf8("Не удалось переключить слой маршрута.\n")+QString::fromLocal8Bit(toggle_->readAll()).right(1200));}
          project_->setEnabled(true);
        });
        connect(toggle_,&QProcess::errorOccurred,this,[this](QProcess::ProcessError error){
          if(error==QProcess::FailedToStart){SetProjectVisible(projectVisible_);project_->setEnabled(true);QMessageBox::warning(this,QString::fromUtf8("Маршрут шаттла"),toggle_->errorString());}
        });
        // Query actual model presence so CLI changes are reflected even while paused.
        presence_=new QProcess(this);
        auto pollTimeout=new QTimer(this);pollTimeout->setSingleShot(true);pollTimeout->setInterval(5000);
        connect(pollTimeout,&QTimer::timeout,presence_,&QProcess::kill);
        connect(presence_,&QProcess::started,pollTimeout,QOverload<>::of(&QTimer::start));
        connect(presence_,QOverload<int,QProcess::ExitStatus>::of(&QProcess::finished),this,[this,pollTimeout](int code,QProcess::ExitStatus status){
          pollTimeout->stop();const auto output=presence_->readAllStandardOutput();
          if(toggle_->state()==QProcess::NotRunning && project_->isEnabled() && code==0 && status==QProcess::NormalExit && output.contains("success: True"))
            SetProjectVisible(output.contains("listvennichnaya_project_route"));
        });
        auto poll=new QTimer(this);poll->setInterval(10000);
        auto query=[this](){if(toggle_->state()==QProcess::NotRunning && project_->isEnabled() && presence_->state()==QProcess::NotRunning)presence_->start("rosservice",QStringList()<<"call"<<"/gazebo/get_world_properties");};
        connect(poll,&QTimer::timeout,this,query);poll->start();
        SetProjectVisible(false);query();
        show();
      }
    }
    connection_=event::Events::ConnectPostRender([this](){
      if(resetLOD_.exchange(false)){lodStates_.clear();lodShadowStates_.clear();}
      auto captureCamera=gui::get_active_camera();
      if(captureCamera){
        const double hfov=pendingHFOV_.exchange(0);
        if(hfov>0)captureCamera->SetHFOV(ignition::math::Angle(hfov));
        if(captureFile_.empty()){
          {std::lock_guard<std::mutex> lock(mutex_);captureFile_.swap(pending_);}
          if(!captureFile_.empty()){captureCamera->SetCaptureData(true);captureFrames_=2;}
        }else if(--captureFrames_==0){
          SaveCapture(captureCamera,captureFile_);captureFile_.clear();
        }
      }
      ++frames_;auto now=Clock::now();double dt=std::chrono::duration<double>(now-start_).count();
      if(dt>=1.0){msgs::Vector3d msg;msg.set_x(frames_/dt);msg.set_y(frames_);msg.set_z(dt);pub_->Publish(msg);frames_=0;start_=now;}
      if(!lodGroups_.isEmpty() && std::chrono::duration<double>(now-lastLOD_).count()>.5){
        lastLOD_=now;auto camera=gui::get_active_camera();if(!camera)return;
        const auto position=camera->WorldPose().Pos();auto scene=camera->GetScene();
        for(int i=0;i<lodGroups_.size();++i){
          const auto group=lodGroups_[i].toObject();const auto center=group["center"].toArray();
          if(center.size()!=3)continue;
          const double dx=position.X()-center[0].toDouble(),dy=position.Y()-center[1].toDouble(),dz=position.Z()-center[2].toDouble();
          const double distance=std::sqrt(dx*dx+dy*dy+dz*dz),limit=group["switch_distance"].toDouble(200)*lodMultiplier_;
          bool near=distance<limit;
          if(lodStates_.count(i) && std::abs(distance-limit)<15)near=lodStates_[i];
          // Thin distant branches are expensive shadow casters even when their
          // visible silhouette must remain detailed. Keep nearby trunk shadows,
          // with a separate stable range; foliage already has shadows disabled.
          bool shadow=distance<110;
          if(lodShadowStates_.count(i) && std::abs(distance-110)<15)shadow=lodShadowStates_[i];
          if(lodStates_.count(i) && lodStates_[i]==near &&
             lodShadowStates_.count(i) && lodShadowStates_[i]==shadow)continue;
          bool complete=true;
          for(const auto &field:{"high","low"})for(const auto &name:group[field].toArray()){
            auto visual=scene->GetVisual(name.toString().toStdString());
            if(visual){
              const bool high=std::string(field)=="high";
              visual->SetVisible(high?near:!near);
              visual->SetCastShadows(high && shadow && name.toString().contains("stems"));
            }else complete=false;
          }
          if(complete){lodStates_[i]=near;lodShadowStates_[i]=shadow;}
        }
      }
    });
  }
  void Projection(ConstGzStringPtr &msg){
    bool ok=false;const double hfov=QString::fromStdString(msg->data()).toDouble(&ok);
    if(!ok || hfov<.3 || hfov>2.4)return;
    pendingHFOV_=hfov;
  }
  void Capture(ConstGzStringPtr &msg){
    const QString captureDir=QDir::homePath()+"/.local/state/listvennichnaya/captures";
    QDir().mkpath(captureDir);
    const std::string prefix=(captureDir+"/").toStdString();
    if(msg->data().compare(0,prefix.size(),prefix)==0){
      std::lock_guard<std::mutex> lock(mutex_);pending_=msg->data();
    }
  }
  void SaveCapture(rendering::UserCameraPtr camera,const std::string &filename){
          camera->SaveFrame(filename);camera->SetCaptureData(false);
          const auto pose=camera->WorldPose();
          QJsonObject metadata;
          metadata["width"]=static_cast<int>(camera->ImageWidth());
          metadata["height"]=static_cast<int>(camera->ImageHeight());
          metadata["hfov_rad"]=camera->HFOV().Radian();
          metadata["vfov_rad"]=camera->VFOV().Radian();
          metadata["position"]=QJsonArray{pose.Pos().X(),pose.Pos().Y(),pose.Pos().Z()};
          metadata["rpy"]=QJsonArray{pose.Rot().Roll(),pose.Rot().Pitch(),pose.Rot().Yaw()};
          if(camera->OgreViewport()){
            const auto stats=camera->OgreViewport()->getTarget()->getStatistics();
            metadata["rendered_triangles"]=static_cast<double>(stats.triangleCount);
            metadata["render_batches"]=static_cast<double>(stats.batchCount);
            metadata["render_last_fps"]=stats.lastFPS;
          }
          QFile meta(QString::fromStdString(filename+".json"));
          if(meta.open(QIODevice::WriteOnly))meta.write(QJsonDocument(metadata).toJson());
  }
};
GZ_REGISTER_GUI_PLUGIN(CampusPreviewMetrics)
}
