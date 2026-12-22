"""Read-only collection guidance. Coverage advice is distinct from solve gates."""
import copy

import cv2
import numpy as np

from .core import Board, angle, camera_matrix, motion_diversity, pose

MIN_TRAIN=12
MIN_VALIDATION=3
RECOMMENDED_TRAIN=24
RECOMMENDED_VALIDATION=6
EXPECTED_MOUNT={'head':'head','wrist_a':'right','wrist_b':'left'}
GRID_LABELS=['左上','上中','右上','左中','中心','右中','左下','下中','右下']


def setup_blockers(session,model=None):
    if session['config']['mode']!='handeye':return []
    out=[];config=session['config']
    if config['mount']!=EXPECTED_MOUNT[config['camera']]:
        out.append('相机与法兰不匹配：右腕 A 必须选右法兰，左腕 B 必须选左法兰；请新建正确会话')
    if model is not None and session['robot_model_sha256']!=model.sha256:
        out.append('机器人模型已变化或反馈映射不匹配，不能混用旧会话，请重新核对并新建会话')
    return out


def view_metrics(board,corners,info):
    points=np.asarray(corners,dtype=float)
    if points.shape!=(board.columns*board.rows,2) or not np.isfinite(points).all():
        raise ValueError('必须检测到全部内角点，且角点坐标为有限数值')
    w,h=info['width'],info['height']
    if np.any(points<0) or np.any(points>=[w,h]):raise ValueError('内角点超出图像范围')
    k,d=camera_matrix(info);C,error=pose(board,points,k,d)
    normal=C[:3,2];z=abs(normal[2]);center=C[:3,:3]@board.points().mean(axis=0)+C[:3,3]
    return {'corner_count':len(points),'expected_corner_count':board.columns*board.rows,
            'complete':True,'margin_px':float(np.min(np.c_[points,[w-1,h-1]-points])),
            'area_fraction':float(cv2.contourArea(cv2.convexHull(points.astype(np.float32)))/(w*h)),
            'center_normalized':(points.mean(axis=0)/[w,h]).tolist(),
            'tilt_deg':float(np.degrees(np.arccos(np.clip(z,0,1)))),
            'normal_x_deg':float(np.degrees(np.arctan2(normal[0],z))),
            'normal_y_deg':float(np.degrees(np.arctan2(normal[1],z))),
            'center_depth_mm':float(center[2]*1000),'reprojection_rms_px':error}


def grid_coverage(samples,info):
    grid=np.zeros(9,int);centers=np.zeros(9,int);all_points=[]
    for sample in samples:
        p=np.asarray(sample.get('corners',[]),dtype=float)
        if p.ndim!=2 or p.shape[1:]!=(2,) or not len(p) or not np.isfinite(p).all():continue
        normalized=p/[info['width'],info['height']]
        valid=np.all((normalized>=0)&(normalized<1),axis=1)
        cells=np.floor(normalized[valid]*3).astype(int)
        for index in set((cells[:,1]*3+cells[:,0]).tolist()):grid[index]+=1
        center=normalized.mean(axis=0)
        if np.all((center>=0)&(center<1)):
            col,row=np.floor(center*3).astype(int);centers[row*3+col]+=1
        all_points.extend(p[valid].tolist())
    hull=0.
    if len(all_points)>=3:
        hull=float(cv2.contourArea(cv2.convexHull(np.asarray(all_points,np.float32)))/(info['width']*info['height']))
    return {'rows':3,'columns':3,'sample_hits':grid.tolist(),'center_hits':centers.tolist(),
            'covered_cells':int(np.count_nonzero(grid)),'hull_fraction':hull,
            'missing_cells':[label for label,n in zip(GRID_LABELS,grid) if n==0]}


def assessment(session,model=None):
    config=session['config'];samples=session['samples'];info=session['solve_camera_info']
    counts={role:sum(s['role']==role for s in samples) for role in ('train','validation','excluded')}
    report={'applicable':config['mode']=='handeye','revision':session['revision'],'counts':counts,
            'targets':{'minimum_train':MIN_TRAIN,'minimum_validation':MIN_VALIDATION,
                       'recommended_train':RECOMMENDED_TRAIN,'recommended_validation':RECOMMENDED_VALIDATION},
            'blockers':setup_blockers(session,model),'warnings':[],'recommendations':[],
            'coverage_policy':'画面网格与板倾角是采集建议；外参求解关键门限是样本数、多轴旋转和独立验证。'}
    if not report['applicable']:return report
    board=Board.model_validate(config['board']);included=[s for s in samples if s['role']!='excluded']
    train=[s for s in included if s['role']=='train'];validation=[s for s in included if s['role']=='validation']
    if len(train)<MIN_TRAIN:report['blockers'].append(f'训练样本 {len(train)}/{MIN_TRAIN}，建议采到 {RECOMMENDED_TRAIN} 张')
    if len(validation)<MIN_VALIDATION:report['blockers'].append(f'独立验证样本 {len(validation)}/{MIN_VALIDATION}，建议采到 {RECOMMENDED_VALIDATION} 张')
    report['coverage']={role:grid_coverage([s for s in included if s['role']==role],info) for role in ('train','validation')}
    per_view=[];valid_train=[];valid_validation=[];sync=[]
    for sample in included:
        item={'id':sample['id'],'role':sample['role'],'issues':[]}
        try:
            view=view_metrics(board,sample['corners'],info);item.update(view)
            G=np.asarray(sample['B_T_G'],dtype=float)
            if (G.shape!=(4,4) or not np.isfinite(G).all() or not np.allclose(G[3],[0,0,0,1],atol=1e-7)
                or not np.allclose(G[:3,:3].T@G[:3,:3],np.eye(3),atol=1e-5) or abs(np.linalg.det(G[:3,:3])-1)>1e-5):
                raise ValueError('安装参考位姿不是有效刚体变换')
            if view['reprojection_rms_px']>1:item['issues'].append('棋盘重投影误差超过 1 px')
            if view['margin_px']<8:report['warnings'].append(f'样本 {sample["id"][:8]} 内角点靠近边缘')
            (valid_train if sample['role']=='train' else valid_validation).append(sample)
        except (ValueError,KeyError,cv2.error) as exc:item['issues'].append(str(exc))
        q=sample.get('quality',{})
        if q.get('blur_score',100)<30:item['issues'].append('清晰度不足 30')
        if q.get('area_fraction',1)<.008:item['issues'].append('棋盘占比不足 0.8%')
        timing=sample.get('synchronization')
        if timing:
            sync.append(timing)
            if timing.get('joint_image_skew_ms',float('inf'))>80:item['issues'].append('图像/关节时间差超过 80 ms')
            if timing.get('stationary_jitter_deg',float('inf'))>.05:item['issues'].append('停稳窗口关节变化超过 0.05°')
            if timing.get('window_seconds',0)<.35:item['issues'].append('停稳窗口不足 0.35 s')
        elif session['backend']=='ros':item['issues'].append('缺少同步/停稳证据')
        if session['backend']=='ros' and (not sample.get('joint_positions_rad') or sample.get('joint_stamp') is None):
            item['issues'].append('缺少原始实际关节或时间戳，不能验证反馈来源')
        per_view.append(item)
    report['per_view']=per_view
    invalid=[s for s in per_view if s['issues']]
    if invalid:report['blockers'].append(f'{len(invalid)} 张样本质量或位姿异常，请检查逐样本报告并排除/重采')
    report['invalid_sample_ids']=[s['id'] for s in invalid]
    diversity=motion_diversity(valid_train);report['motion']=diversity
    if not diversity['sufficient']:report['blockers'].append('训练旋转激励不足：总旋转跨度需 ≥20°，第二旋转方向需 ≥4°；避免只平移或只绕一根轴')
    views=[s for s in per_view if 'tilt_deg' in s]
    def span(key):return float(np.ptp([s[key] for s in views])) if views else 0.
    report['views']={'normal_x_span_deg':span('normal_x_deg'),'normal_y_span_deg':span('normal_y_deg'),
                     'tilt_span_deg':span('tilt_deg'),'depth_span_mm':span('center_depth_mm'),
                     'depth_min_mm':min((s['center_depth_mm'] for s in views),default=None),
                     'depth_max_mm':max((s['center_depth_mm'] for s in views),default=None)}
    overlap=[]
    for sample in valid_validation:
        B=np.array(sample['B_T_G'])
        for old in valid_train:
            A=np.array(old['B_T_G'])
            if np.linalg.norm(A[:3,3]-B[:3,3])<.002 and angle(A,B)<1:
                overlap.append({'validation_id':sample['id'],'training_id':old['id']});break
    report['validation_overlap']=overlap
    if overlap:report['blockers'].append(f'{len(overlap)} 张验证图的机器人姿态与训练集重复；请另采未用于训练的姿态')
    report['synchronization']={'checked_samples':len(sync),'max_skew_ms':max((s['joint_image_skew_ms'] for s in sync),default=None),
                               'max_jitter_deg':max((s['stationary_jitter_deg'] for s in sync),default=None)}
    missing=report['coverage']['train']['missing_cells']
    if missing:report['recommendations'].append('画面覆盖可补：'+'、'.join(missing)+'；优先保证完整棋盘和多轴旋转，不必强行贴边')
    if min(report['views']['normal_x_span_deg'],report['views']['normal_y_span_deg'])<10:
        report['recommendations'].append('增加棋盘法向在画面横向、纵向的不同倾角，避免所有照片正对或同一倾角')
    if len(train)<RECOMMENDED_TRAIN:report['recommendations'].append(f'建议训练样本采到 {RECOMMENDED_TRAIN} 张；数量不能替代姿态差异')
    if len(validation)<RECOMMENDED_VALIDATION:report['recommendations'].append(f'另采 {max(0,RECOMMENDED_VALIDATION-len(validation))} 张不同姿态作为独立验证')
    report['ready_to_solve']=not report['blockers']
    report['warnings']=list(dict.fromkeys(report['warnings']))
    return report


def current_guidance(session,frame,corners,quality,stability,G=None,model=None):
    blockers=setup_blockers(session,model);warnings=[];view=None;nearest=None
    board=Board.model_validate(session['config']['board'])
    if corners is None:blockers.append(f'未检测到完整 {board.columns}×{board.rows} 内角点；检查遮挡、出画、反光和棋盘规格')
    else:
        try:
            view=view_metrics(board,corners,session['solve_camera_info'])
            if view['reprojection_rms_px']>1:blockers.append('当前帧重投影误差超过 1 px，核对原点、内参和棋盘规格')
            if view['margin_px']<8:warnings.append('内角点距边缘不足 8 px，请稍留余量')
        except (ValueError,cv2.error) as exc:blockers.append(str(exc))
    if quality.get('blur_score',0)<30:blockers.append('画面模糊，请改善照明并停稳')
    if quality.get('area_fraction',0)<.008:blockers.append('棋盘过小，完整内角点区域至少占画面 0.8%')
    if not stability.get('ready'):blockers.append(stability.get('error') or '等待实际关节停稳与图像时间匹配')
    if stability.get('ready') and G is None:blockers.append('缺少当前安装参考的实际 FK 位姿')
    if G is not None:
        candidates=[]
        for old in session['samples']:
            if old['role']=='excluded' or 'B_T_G' not in old:continue
            A=np.asarray(old['B_T_G']);distance=float(np.linalg.norm(A[:3,3]-G[:3,3])*1000);rotation=angle(A,G)
            candidates.append({'id':old['id'],'translation_mm':distance,'rotation_deg':rotation})
            if distance<2 and rotation<1:blockers.append('当前姿态与已采样本重复；遥操作改变朝向，再停稳采集');break
        if candidates:nearest=min(candidates,key=lambda x:x['translation_mm']/2+x['rotation_deg'])
    if any(s.get('frame_sequence')==frame.sequence and s['role']!='excluded' for s in session['samples']) and session['backend']=='ros':
        blockers.append('当前图像帧已保存，等待下一帧和新的姿态')
    return {'session_id':session['id'],'revision':session['revision'],'sequence':frame.sequence,
            'capture_ready':not blockers,'blockers':list(dict.fromkeys(blockers)),'warnings':warnings,
            'view':view,'nearest_pose':nearest,'stability':copy.deepcopy(stability),
            'policy':'仅采集图像与实际反馈，不接管遥操作控制；保存前服务器会重新校验。'}
