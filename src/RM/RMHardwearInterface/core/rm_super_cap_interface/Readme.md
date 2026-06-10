# rm_super_cap_interface

# 资料

适配的超级电容板
1. [RM25_SCV5](https://github.com/HKUSTGZ-ROBOMASTER-PNX/RM25_SCV5)
2. [RM25_SCV5.5](https://github.com/HKUSTGZ-ROBOMASTER-PNX/RM25_SCV5.5)

通信基于 [rm_candevice_hardware_interface](../rm_candevice_hardware_interface/)

# 配置

```xml

<joint name="Joint">

  <param name="type">RM_hardware_interface/RMSuperCap</param>

  <param name="can_id">0xB4</param>
  <param name="send_can_id">0xC5</param>
  <param name="power_limit">45</param>
  <param name="debug">true</param>


</joint>

```

暴露的接口

**state**
1. cap_state
2. cap_voltage
3. input_power
4. cap_power (v5.5)

**command**
1. cap_state
2. fly_extra
3. power_limit
4. battery_consumption (v5.5)