# Reviewed runtime documentation only. Never recursively package test evidence,
# report snapshots, caches or historical acceptance reports from docs/.
set(AVIATOR_DELIVERY_DOCUMENTS
  AVIATOR机器人驾驶飞机控制系统软件架构设计方案.md
  AVIATOR机器人状态机设计.md
  AVIATOR_ZMQ协议格式说明.md
  AVIATOR故障编码规范.md
  AVIATOR_RS422通信协议规范.md
  AVIATOR_RS422状态切换使用说明.md
  AVIATOR_RS422故障信息及处置交接说明.md
  AVIATOR版本与校验码实现方案.md
  AVIATOR软件版本号规范.md
  AVIATOR软件校验码规范.md
  AVIATOR语音提醒设计.md
  AVIATOR桌面启动器实现方案.md
  构建系统说明.md
  离线部署配置说明.md
  项目目录与迁移说明.md
  常见问题.md
  start_aviator启动脚本实现与逻辑说明.md
  start_wheel_bandwidth使用说明.md
  轮盘运动精度测试UI.md
  RH56FTP右手RS485独立测试流程.md
  Logger配置与图像记录实现说明.md
  AVIATOR交付范围与验证说明-22.0.0.md
)
foreach(document IN LISTS AVIATOR_DELIVERY_DOCUMENTS)
  install(FILES "${PROJECT_SOURCE_DIR}/docs/${document}"
    DESTINATION "${CMAKE_INSTALL_DOCDIR}/docs")
endforeach()
install(DIRECTORY "${PROJECT_SOURCE_DIR}/docs/assets/"
  DESTINATION "${CMAKE_INSTALL_DOCDIR}/docs/assets"
  FILES_MATCHING PATTERN "*.png" PATTERN "*.svg" PATTERN "*.md")

# Keep each component's original notice text separately and traceably.
install(FILES "${PROJECT_SOURCE_DIR}/LICENSE" DESTINATION "${CMAKE_INSTALL_DOCDIR}")
foreach(component coal-3.0.4 cppzmq-4.11.0 lodepng marchingcubecpp mcap-2.1.3
    mujoco-3.4.0 pin_ik-2.2.0 pinocchio-3.9.0 ruckig-0.15.3 sml-1.2.0
    trianglemeshdistance xCoreSDK-0.7.1)
  foreach(notice LICENSE LICENSE.md LICENSE.txt COPYING COPYRIGHT)
    if(EXISTS "${PROJECT_SOURCE_DIR}/third_party/${component}/${notice}")
      install(FILES "${PROJECT_SOURCE_DIR}/third_party/${component}/${notice}"
        DESTINATION "${CMAKE_INSTALL_DOCDIR}/licenses/${component}")
    endif()
  endforeach()
endforeach()
install(FILES "${PROJECT_SOURCE_DIR}/third_party/marchingcubecpp/README.md"
  DESTINATION "${CMAKE_INSTALL_DOCDIR}/licenses/marchingcubecpp")
install(FILES "${PROJECT_SOURCE_DIR}/nodes/aviator_monitor/web/THIRD_PARTY_NOTICES.md"
  DESTINATION "${CMAKE_INSTALL_DOCDIR}/licenses/monitor-web")
if(DEFINED NLOPT_VERSION AND EXISTS "${PROJECT_SOURCE_DIR}/licenses/nlopt-${NLOPT_VERSION}")
  install(DIRECTORY "${PROJECT_SOURCE_DIR}/licenses/nlopt-${NLOPT_VERSION}/"
    DESTINATION "${CMAKE_INSTALL_DOCDIR}/licenses/nlopt-${NLOPT_VERSION}")
endif()
