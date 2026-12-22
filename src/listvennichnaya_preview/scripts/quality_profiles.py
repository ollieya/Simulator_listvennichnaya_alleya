"""Два профиля рендера одной метрической сцены Gazebo Classic."""
from pathlib import Path
import json,xml.etree.ElementTree as ET

def build(root,save_xml,sub):
    settings=json.loads((root/'config/rendering.json').read_text());count=0
    for path in sorted((root/'worlds').glob('preview_*_d[01].world')):
        tree=ET.parse(path);world=tree.find('world');plugin=world.find("gui/plugin[@name='campus_preview_metrics']")
        for old in list(plugin.findall('route_plan_file')):plugin.remove(old)
        lodfile=root/'docs/vegetation_lod.json'
        if lodfile.exists():
            old=plugin.find('lod_data')
            if old is not None:plugin.remove(old)
            data=json.loads(lodfile.read_text());sub(plugin,'lod_data',json.dumps(data['groups'] if isinstance(data,dict) else data))
        scene=world.find('scene')
        if scene.find('sky') is None:
            sky=sub(scene,'sky');sub(sky,'time',11.0);clouds=sub(sky,'clouds');sub(clouds,'speed',0);sub(clouds,'humidity',.72);sub(clouds,'mean_size',.6);sub(clouds,'ambient','.86 .87 .88 1')
        quality=plugin.find('render_quality')
        if quality is None:quality=sub(plugin,'render_quality')
        quality.text='maximum';world.find('scene/shadows').text='true';save_xml(tree.getroot(),path)
        standard=ET.fromstring(ET.tostring(tree.getroot()));sw=standard.find('world');sw.find('scene/shadows').text='false';sp=sw.find("gui/plugin[@name='campus_preview_metrics']")
        # Standard uses its static background. SkyX volumetric clouds allocate
        # extra shadow textures even with scene shadows disabled and can fail
        # in WSL's OpenGL bridge before the real scene is initialized.
        standard_sky=sw.find('scene/sky')
        if standard_sky is not None:sw.find('scene').remove(standard_sky)
        sp.find('render_quality').text='standard'
        for field in ['window_width','window_height']:
            old=sp.find(field)
            if old is not None:sp.remove(old)
            sub(sp,field,settings['standard'][field])
        save_xml(standard,path.with_name(path.stem+'_standard.world'));count+=1
    (root/'docs/rendering_profiles_audit.json').write_text(json.dumps({'profiles':settings,'camera_world_pairs':count,'same_geometry':True,'same_collisions':True},ensure_ascii=False,indent=2),encoding='utf-8')
    print('QUALITY_PROFILES',count,'camera pairs',flush=True)

if __name__=='__main__':
    from generate_preview import save_xml,sub
    build(Path(__file__).resolve().parents[1],save_xml,sub)
