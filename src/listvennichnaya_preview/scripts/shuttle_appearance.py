"""Материалы статического экземпляра; исходная конструкция не меняется."""
from pathlib import Path
import xml.etree.ElementTree as ET
from PIL import Image
import math
NS={'c':'http://www.collada.org/2005/11/COLLADASchema'}
ET.register_namespace('',NS['c'])
def prepare(root):
    vehicle=root.parent/'vehicle_description'
    if not vehicle.is_dir():
        import subprocess
        vehicle=Path(subprocess.check_output(['rospack','find','vehicle_description'],text=True).strip())
    target=root/'models/listvennichnaya_static_shuttle/meshes';target.mkdir(parents=True,exist_ok=True)
    (target.parent/'model.config').write_text('<model><name>Static shuttle appearance assets</name><version>1.0</version><sdf version="1.6">model.sdf</sdf><description>Material copies for the existing static shuttle</description></model>')
    (target.parent/'model.sdf').write_text('<sdf version="1.6"><model name="static_shuttle_appearance_assets"><static>true</static><link name="assets"/></model></sdf>')
    environment=root/'models/listvennichnaya_preview_environment/materials'
    reflection=Image.new('RGB',(256,256));pixels=reflection.load()
    for y in range(256):
        t=y/255
        for x in range(256):
            cloud=3*math.sin(x*.09+y*.047)*math.sin(y*.08)
            base=[115+54*t,140+35*t,154+22*t] if t<.62 else [100+15*t,111+19*t,108+22*t]
            pixels[x,y]=tuple(int(v+cloud) for v in base)
    reflection.save(environment/'textures/soft_environment.png')
    (environment/'scripts/static_glass.material').write_text('''material campus/ShuttleGlass
{
 technique
 {
  pass
  {
   ambient 0.6 0.65 0.68 1
   diffuse 0.68 0.73 0.76 1
   specular 0.7 0.8 0.9 1 65
   texture_unit
   {
    texture soft_environment.png
    env_map spherical
    filtering trilinear
   }
  }
 }
}
material campus/AutumnWater
{
 technique
 {
  pass
  {
   ambient 0.24 0.26 0.24 1
   diffuse 0.32 0.36 0.34 1
   specular 0.5 0.55 0.6 1 70
   texture_unit
   {
    texture soft_environment.png
    env_map spherical
    filtering trilinear
   }
  }
 }
}
''')
    for source in ['shuttle_glass.dae','shuttle_wheel_tire.dae','shuttle_wheel_rim.dae']:
        tree=ET.parse(vehicle/'meshes'/source)
        for shader in tree.findall('.//c:profile_COMMON/c:technique',NS):
            for key,rgba in [('ambient','.35 .42 .45 1'),('diffuse','.16 .23 .27 1'),('specular','.55 .60 .62 1')]:
                for field in shader.findall('.//c:'+key+'/c:color',NS):
                    if source=='shuttle_glass.dae':field.text=rgba
                    elif key=='ambient':field.text='.28 .29 .28 1'
            for field in shader.findall('.//c:shininess/c:float',NS):field.text='42' if source=='shuttle_glass.dae' else '16'
        tree.write(target/source,encoding='utf-8',xml_declaration=True)
