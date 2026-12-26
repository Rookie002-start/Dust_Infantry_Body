# 项目算法层装配 — 门禁符号 ALG_XXX 为项目私有（框架算法层是 DUST_ 前缀的 submodule）

if(CONFIG_ALG_LQR_ESO)
	target_sources(app PRIVATE
		${CMAKE_CURRENT_SOURCE_DIR}/lqr_eso/yaw_lqr_eso.cpp
		${CMAKE_CURRENT_SOURCE_DIR}/notch/notch.cpp
	)
	target_include_directories(app PRIVATE
		${CMAKE_CURRENT_SOURCE_DIR}/lqr_eso
		${CMAKE_CURRENT_SOURCE_DIR}/notch
	)
endif()

if(CONFIG_ALG_PRBS_ISID)
	target_sources(app PRIVATE
		${CMAKE_CURRENT_SOURCE_DIR}/prbs_isid/src/prbs_excitation.c
		${CMAKE_CURRENT_SOURCE_DIR}/prbs_isid/src/nonparametric_id.c
		${CMAKE_CURRENT_SOURCE_DIR}/prbs_isid/src/parametric_isid.c
		${CMAKE_CURRENT_SOURCE_DIR}/prbs_isid/src/prbs_isid.c
	)
	target_include_directories(app PRIVATE
		${CMAKE_CURRENT_SOURCE_DIR}/prbs_isid/include
	)
	target_compile_options(app PRIVATE
		$<$<COMPILE_LANGUAGE:C>:-fno-fast-math>
		$<$<COMPILE_LANGUAGE:C>:-fno-finite-math-only>
	)
endif()
