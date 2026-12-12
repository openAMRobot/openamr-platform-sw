# Point CycloneDDS at the workspace config, unless the site has set its own (#230).
if [ -z "${CYCLONEDDS_URI:-}" ]; then
  export CYCLONEDDS_URI="file://$COLCON_CURRENT_PREFIX/share/openamrobot_bringup/config/cyclonedds.xml"
fi
