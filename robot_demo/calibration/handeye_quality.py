"""Post-fit diagnostics. Holdout observations never fit X or the board reference."""
from itertools import combinations

import cv2
import numpy as np

from .core import angle, homogeneous

ALGORITHMS={'park':cv2.CALIB_HAND_EYE_PARK,'tsai':cv2.CALIB_HAND_EYE_TSAI,'horaud':cv2.CALIB_HAND_EYE_HORAUD}


def fit_transform(robot,visual,method):
    R,t=cv2.calibrateHandEye([G[:3,:3] for G in robot],[G[:3,3] for G in robot],
                           [C[:3,:3] for C in visual],[C[:3,3] for C in visual],method=ALGORITHMS[method])
    X=homogeneous(R,t)
    if (not np.isfinite(X).all() or not np.allclose(R.T@R,np.eye(3),atol=1e-5)
        or abs(np.linalg.det(R)-1)>1e-5 or np.linalg.norm(t)>1):
        raise ValueError('未生成合理的刚体安装变换')
    return X


def difference(A,B):
    return {'translation_mm':float(np.linalg.norm(A[:3,3]-B[:3,3])*1000),'rotation_deg':angle(A,B)}


def evaluate(board,train,validation,visual,held,k,d,X,Y,method):
    robot=[np.asarray(s['B_T_G']) for s in train]
    def prediction(group):
        items=[]
        for sample in group:
            # Y and X are fitted from TRAINING only, including for validation.
            C=np.linalg.inv(np.asarray(sample['B_T_G'])@X)@Y
            points=(C[:3,:3]@board.points().T+C[:3,3,None]).T
            error=None
            if np.all(points[:,2]>0):
                predicted=cv2.projectPoints(board.points(),cv2.Rodrigues(C[:3,:3])[0],C[:3,3],k,d)[0].reshape(-1,2)
                error=float(np.sqrt(np.mean(np.sum((predicted-np.asarray(sample['corners']))**2,axis=1))))
            items.append({'id':sample['id'],'predicted_board_rms_px':error,'in_front':error is not None})
        values=[i['predicted_board_rms_px'] for i in items if i['in_front']]
        return {'median_px':float(np.median(values)) if values else None,'max_px':max(values,default=None),
                'all_in_front':all(i['in_front'] for i in items),'per_view':items,
                'reference':'使用训练集拟合的安装外参和固定棋盘位置预测，验证图不参与拟合'}
    comparison=[]
    for name in ALGORITHMS:
        try:
            fit=fit_transform(robot,visual,name)
            comparison.append({'method':name,'valid':True,'G_T_C':fit.tolist(),**difference(fit,X)})
        except (ValueError,cv2.error,np.linalg.LinAlgError) as exc:comparison.append({'method':name,'valid':False,'error':str(exc)})
    # Deterministic leave-group-out fits are a sensitivity check, not a CI.
    resamples=[]
    for fold in range(min(8,len(train))):
        indices=[i for i in range(len(train)) if i%8!=fold]
        if len(indices)<8:continue
        try:
            fit=fit_transform([robot[i] for i in indices],[visual[i] for i in indices],method)
            resamples.append({'fold':fold,'training_count':len(indices),'valid':True,**difference(fit,X)})
        except (ValueError,cv2.error,np.linalg.LinAlgError) as exc:resamples.append({'fold':fold,'valid':False,'error':str(exc)})
    def summarize(items):
        good=[x for x in items if x['valid']]
        return {'successful':len(good),'attempted':len(items),
                'max_translation_mm':max((x['translation_mm'] for x in good),default=None),
                'max_rotation_deg':max((x['rotation_deg'] for x in good),default=None)}
    consensus=summarize(comparison);stability=summarize(resamples)
    warnings=[]
    if consensus['successful']<2 or any(x['valid'] and (x['translation_mm']>10 or x['rotation_deg']>2) for x in comparison):
        warnings.append('不同手眼算法的安装外参差异较大或求解退化，需复核姿态激励、原点和离群样本')
    if stability['successful']!=stability['attempted'] or any(x['valid'] and (x['translation_mm']>10 or x['rotation_deg']>2) for x in resamples):
        warnings.append('去掉部分训练图后外参变化较大，建议增加多轴姿态并检查高残差样本')
    pixel={'training':prediction(train),'validation':prediction(validation)}
    if not all(v['all_in_front'] for v in pixel.values()):warnings.append('固定棋盘预测落在相机后方，请检查变换方向和原点')
    def paired(group,observations):
        items=[]
        # Bound diagnostics for large archived sessions without hiding the count.
        pairs=list(combinations(range(len(group)),2))
        for i,j in pairs[::max(1,len(pairs)//1000+1)]:
            A=np.linalg.inv(np.array(group[j]['B_T_G']))@np.array(group[i]['B_T_G'])
            B=observations[j]@np.linalg.inv(observations[i]);items.append(difference(A@X,X@B))
        return {'pairs_checked':len(items),'pairs_total':len(pairs),
                'rms_translation_mm':float(np.sqrt(np.mean([x['translation_mm']**2 for x in items]))) if items else None,
                'max_rotation_deg':max((x['rotation_deg'] for x in items),default=None)}
    return {'pixel_prediction':pixel,'method_comparison':comparison,'method_consensus':consensus,
            'thresholds':{'method_or_subset_translation_mm':10,'method_or_subset_rotation_deg':2,
                          'minimum_valid_methods':2,'require_all_subsets_valid':True},
            'training_subset_stability':{**stability,'fits':resamples,'is_confidence_interval':False},
            'relative_motion_residual':{'training':paired(train,visual),'validation':paired(validation,held)},
            'warnings':warnings,'review_required':bool(warnings),
            'note':'算法一致性/子集稳定性不能证明绝对精度。独立验证不参与外参或棋盘参考拟合；不自动删样本。'}
