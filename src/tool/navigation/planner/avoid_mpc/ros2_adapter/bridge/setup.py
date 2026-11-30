from setuptools import setup
setup(name='uav_avoid_mpc_bridge',version='0.1.0',packages=['uav_avoid_mpc_bridge'],
      data_files=[('share/ament_index/resource_index/packages',['resource/uav_avoid_mpc_bridge']),
                  ('share/uav_avoid_mpc_bridge',['package.xml'])],
      install_requires=['setuptools'],license='Apache-2.0',
      entry_points={'console_scripts':['navigation = uav_avoid_mpc_bridge.navigation:main']})
