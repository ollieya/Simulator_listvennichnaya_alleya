"""Visual-only facade plantings; image-observed groups, approximate anchors."""
import json,math
import random
from avenue_trees import larch
from vegetation_assets import limb, spruce, shrub

def ellipsoid(mesh,x,y,z,rx,ry,rz,seed):
    begin=len(mesh.v)
    def point(i,j):
        j%=8
        lat=-math.pi/2+i*math.pi/4;phi=j*math.tau/8
        rough=1+.075*math.sin(seed+i*2.7+j*1.9)
        return [x+rx*math.cos(lat)*math.cos(phi)*rough,y+ry*math.cos(lat)*math.sin(phi)*rough,z+rz*math.sin(lat)]
    for i in range(4):
        for j in range(8):mesh.quad(point(i,j),point(i,j+1),point(i+1,j+1),point(i+1,j))
    # Smooth lobe normals remove the stacked faceted-cone appearance without
    # increasing polygon count or changing plant positions and dimensions.
    for k in range(begin,len(mesh.v)):
        p=mesh.v[k];n=[(p[0]-x)/(rx*rx),(p[1]-y)/(ry*ry),(p[2]-z)/(rz*rz)]
        length=math.sqrt(sum(v*v for v in n));mesh.norm[k]=[v/length for v in n]

def branch(mesh,a,b,r):
    # Compatibility wrapper for old modules; use a smoothly tapered real branch.
    limb(mesh,a,b,r,r*.38,5)

def build(root,Mesh,add,link,sub,model,write,G,bgeom,paving,water,barriers,existing_trees,mesh_stats):
    cfg=json.loads((root/'config/facade_greenery.json').read_text());buildings=G.merge(bgeom.values())
    crowns={'spruce':Mesh(),'larch':Mesh()};uv={'spruce':[],'larch':[]};stems=Mesh();spruce_layers=[Mesh(),Mesh(),Mesh()];larch_leaves=[Mesh(),Mesh(),Mesh()];bushes=[Mesh(),Mesh(),Mesh()];accepted=[];omitted=[]
    for group_index,group in enumerate(cfg['groups']):
        r=bgeom[group['building']].polygons()[0][0];ring=r[:-1]
        if sum(a[0]*b[1]-b[0]*a[1] for a,b in zip(ring,ring[1:]+ring[:1]))<0:ring.reverse()
        ring=ring+[ring[0]];plants=group.get('plants')
        if plants is None:
            a,b=ring[group['edge']:group['edge']+2];length=math.dist(a,b);plants=[];t=group['from_t']
            while t<=group['to_t']+1e-8:
                plants.append(dict(group,t=t));t+=group['step_m']/length
        for index,item in enumerate(plants):
            spec=dict(group,**item);a,b=ring[spec['edge']:spec['edge']+2];length=math.dist(a,b);nx,ny=(b[1]-a[1])/length,-(b[0]-a[0])/length
            t=spec['t'];x=a[0]+(b[0]-a[0])*t+nx*spec['offset_m'];y=a[1]+(b[1]-a[1])*t+ny*spec['offset_m'];point=G.point([x,y]);kind=group['kind']
            radius=spec.get('radius_m',.23);ground=radius*1.15 if kind in ['shrubs','pruned_shrubs'] else .23
            crown=spec.get('width_m',ground*2)/2
            record={'group':group['id'],'building':group['building'],'kind':kind,'xy':[x,y],'ground_radius_m':ground,'height_m':spec['height_m'],'source':group['source'],'status':cfg['status']}
            reason=None
            if point.distance(paving)<ground+.15:reason='paving_or_entrance'
            elif point.distance(buildings)<max(ground+.3,crown*.8):reason='building'
            elif point.distance(water)<ground+.2:reason='water'
            elif point.distance(barriers)<ground+.25:reason='barrier'
            elif any(math.dist([x,y],p)<ground+.55 for p in existing_trees):reason='existing_trunk'
            elif any(math.dist([x,y],p['xy'])<ground+p['ground_radius_m']+.15 for p in accepted):reason='plant_spacing'
            if reason:omitted.append(dict(record,reason=reason));continue
            accepted.append(record);seed=group_index*100+index;h=spec['height_m']
            if kind=='larch':
                larch(stems,larch_leaves,x,y,h,spec['width_m']/2,seed,'standard')
            elif kind=='spruce':
                spruce(stems,spruce_layers,x,y,h,spec['width_m']/2,seed,detail=1)
            else:
                shrub(stems,bushes,x,y,h,radius,seed,pruned=(kind=='pruned_shrubs'))
    add('facade_plant_stems',stems,(.27,.225,.16,1),False)
    for i,color in enumerate([(.15,.21,.17,1),(.20,.27,.21,1),(.25,.30,.24,1)]):add('facade_spruce_volume_'+str(i),spruce_layers[i],color,False,shadows=False)
    for i,color in enumerate([(.48,.39,.20,1),(.38,.35,.20,1),(.54,.43,.23,1)]):add('facade_larch_needles_'+str(i),larch_leaves[i],color,False,shadows=False)
    for index,color in enumerate([(.25,.28,.15,1),(.33,.32,.17,1),(.39,.30,.19,1)]):add('facade_shrub_foliage_'+str(index),bushes[index],color,False,shadows=False)
    for kind,mesh in crowns.items():
        if not mesh.v:continue
        name='facade_'+kind+'_crowns';texture='facade_spruce.png' if kind=='spruce' else 'autumn_larch.png'
        mesh.save(model/'meshes'/(name+'.dae'),'../materials/textures/'+texture,uv[kind])
        visual=sub(link,'visual',name=name);sub(sub(sub(visual,'geometry'),'mesh'),'uri','model://'+model.name+'/meshes/'+name+'.dae');sub(visual,'cast_shadows','false')
        script=sub(sub(visual,'material'),'script');sub(script,'uri','model://'+model.name+'/materials/scripts');sub(script,'uri','model://'+model.name+'/materials/textures');sub(script,'name','campus/facade_spruce' if kind=='spruce' else 'campus/autumn_larch')
        mesh_stats.append({'name':name,'triangles':len(mesh.v)//3,'collision':False,'same_visual_collision_mesh':False})
    write(root/'docs/facade_greenery_audit.json',{'status':cfg['status'],'accepted':accepted,'omitted':omitted,'physical_collisions_added':False,
        'asset_method':'Собственная пространственная геометрия ветвей, спадающих хвойных побегов и мелких листьев; без шаров/эллипсоидов, прозрачных крон и одинаковых горизонтальных ярусов',
        'visual_sources':['IMG_6013/frame_040.000s.jpg','IMG_6013/frame_090.000s.jpg','IMG_6013/frame_180.000s.jpg'],
        'morphology_confidence':'Общий характер по видео; отдельные ветви и листовые группы процедурные, не натурный обмер'})
