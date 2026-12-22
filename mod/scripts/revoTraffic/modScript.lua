-- The game runs this when RevoTraffic is installed in the mods folder: starts the traffic director by itself.
-- (The World Editor finds lua/ge/extensions/editor/revoTraffic.lua without help.)
if not rawget(_G, 'revoTraffic_director') then
  setExtensionUnloadMode('revoTraffic_director', 'manual')
  extensions.load('revoTraffic_director')
end
