import logging
import py_trees
from src.behavior_tree.nodes.actions import BaseAction

logger = logging.getLogger(__name__)

class Intercept(BaseAction):
    """Intercept - 공격적 가로채기 기동
    
    특징:
    - 상대의 예상 경로를 예측해 앞질러갑니다 (Lead 추적).
    - 지정된 목표 속도와 고도를 유지하여 빠르게 접근합니다.
    """
    
    def __init__(self, name: str = "Intercept",
                 target_speed_kt: float = 450.0,
                 target_altitude_ft: float = 4000.0):
        super().__init__(name)
        self.target_speed_kt = target_speed_kt
        self.target_altitude_ft = target_altitude_ft
        
    def update(self) -> py_trees.common.Status:
        try:
            obs = self.blackboard.observation
            
            # 내 기체의 현재 상태 정보
            ego_vc_kts = obs.get("ego_vc_kts", 300.0)
            ego_altitude_ft = obs.get("ego_altitude_ft", 5000.0)
            alt_gap_ft = obs.get("alt_gap_ft", 0.0)  # 양수면 적이 위, 음수면 적이 아래
            
            # [핵심 수정] 파라미터를 무시하고, 적기 고도보다 500ft 위를 동적으로 목표로 잡습니다.
            dynamic_target_alt = ego_altitude_ft + alt_gap_ft + 500.0

            # 1초 후 적의 미래 위치를 향한 방향각(TAU) - 예상 경로 가로채기 목적
            # 만약 관측값이 누락되었다면 현재 위치 기준(tau_deg)으로 대체
            tau_normalized = obs.get("tau_lead_deg", obs.get("tau_deg", 0.0))
            tau_deg = tau_normalized * 180.0
            
            # 1. 고도 제어: 적의 고도에 맞춰 능동적으로 상승/하강
            alt_diff = dynamic_target_alt - ego_altitude_ft
            if alt_diff > 800:
                delta_altitude_idx = 4  # 급상승
            elif alt_diff > 200:
                delta_altitude_idx = 3  # 상승
            elif alt_diff < -800:
                delta_altitude_idx = 0  # 급하강
            elif alt_diff < -200:
                delta_altitude_idx = 1  # 하강
            else:
                delta_altitude_idx = 2  # 유지

            # 2. 방향 제어: 예측된 경로(Lead)를 향해 강하게 선회
            if abs(tau_deg) < 5.0:
                delta_heading_idx = 4  # 직진 (오차 5도 이내)
            elif tau_deg > 0:
                if abs(tau_deg) > 45.0:
                    delta_heading_idx = 8  # 급우회전
                elif abs(tau_deg) > 15.0:
                    delta_heading_idx = 7  # 강우회전
                else:
                    delta_heading_idx = 6  # 중우회전
            else:
                if abs(tau_deg) > 45.0:
                    delta_heading_idx = 0  # 급좌회전
                elif abs(tau_deg) > 15.0:
                    delta_heading_idx = 1  # 강좌회전
                else:
                    delta_heading_idx = 2  # 중좌회전
                    
            # 3. 속도 제어: 파라미터로 받은 목표 속도에 맞춤
            speed_diff = self.target_speed_kt - ego_vc_kts
            if speed_diff > 50:
                delta_velocity_idx = 4  # 급가속
            elif speed_diff > 10:
                delta_velocity_idx = 3  # 가속
            elif speed_diff < -50:
                delta_velocity_idx = 0  # 급감속
            elif speed_diff < -10:
                delta_velocity_idx = 1  # 감속
            else:
                delta_velocity_idx = 2  # 유지

            self.set_action(delta_altitude_idx, delta_heading_idx, delta_velocity_idx)
            return py_trees.common.Status.SUCCESS
            
        except (KeyError, AttributeError, TypeError) as e:
            logger.warning(f"Intercept 실행 실패: {e}")
            # 오류 발생 시 기본값(고도유지, 직진, 속도유지) 세팅
            self.set_action(2, 4, 2)
            return py_trees.common.Status.FAILURE