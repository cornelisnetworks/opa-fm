# BEGIN_ICS_COPYRIGHT8 ****************************************
# 
# Copyright (c) 2015-2017, Intel Corporation
# Copyright (c) 2021-2026, Cornelis Networks
# 
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
# 
#     * Redistributions of source code must retain the above copyright notice,
#       this list of conditions and the following disclaimer.
#     * Redistributions in binary form must reproduce the above copyright
#       notice, this list of conditions and the following disclaimer in the
#       documentation and/or other materials provided with the distribution.
#     * Neither the name of Cornelis Networks nor the names of its contributors
#       may be used to endorse or promote products derived from this software
#       without specific prior written permission.
# 
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
# FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
# DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
# OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
# 
# END_ICS_COPYRIGHT8   ****************************************
# Makefile for Inc

# Include Make Control Settings
include $(TL_DIR)/$(PROJ_FILE_DIR)/Makesettings.project

#=============================================================================#
# Definitions:
#-----------------------------------------------------------------------------#

# Name of SubProjects
DS_SUBPROJECTS	= 
# name of executable or downloadable image
EXECUTABLE		= # Inc$(EXE_SUFFIX)
# list of sub directories to build
DIRS			= 
# C files (.c)
CFILES			= \
				# Add more c files here
# C++ files (.cpp)
CCFILES			= \
				# Add more cpp files here
# lex files (.lex)
LFILES			= \
				# Add more lex files here
# archive library files (basename, $ARFILES will add MOD_LIB_DIR/prefix and suffix)
LIBFILES = 
# Windows Resource Files (.rc)
RSCFILES		=
# Windows IDL File (.idl)
IDLFILE			=
# Windows Linker Module Definitions (.def) file for dll's
DEFFILE			=
# targets to build during INCLUDES phase (add public includes here)
INCLUDE_TARGETS	= \
				$(COMMON_SRCDIR)/ib_debug.h \
				$(COMMON_SRCDIR)/ib_dm.h \
				$(COMMON_SRCDIR)/ib_generalServices.h \
				$(COMMON_SRCDIR)/ib_helper.h \
				$(COMMON_SRCDIR)/ib_mad.h \
				$(COMMON_SRCDIR)/ib_pkt.h \
				$(COMMON_SRCDIR)/ib_rmpp.h \
				$(COMMON_SRCDIR)/ib_sa_records.h \
				$(COMMON_SRCDIR)/ib_sa_records_priv.h \
				$(COMMON_SRCDIR)/ib_sd.h \
				$(COMMON_SRCDIR)/ib_sd_priv.h \
				$(COMMON_SRCDIR)/ib_cm.h \
				$(COMMON_SRCDIR)/ib_sm_priv.h \
				$(COMMON_SRCDIR)/ib_sm_types.h \
				$(COMMON_SRCDIR)/ib_status.h \
				$(COMMON_SRCDIR)/ib_types.h \
				$(COMMON_SRCDIR)/ipublic.h \
				$(COMMON_SRCDIR)/stl_helper.h \
				$(COMMON_SRCDIR)/stl_mad_priv.h \
				$(COMMON_SRCDIR)/stl_mad_types.h \
				$(COMMON_SRCDIR)/stl_pa_priv.h \
				$(COMMON_SRCDIR)/stl_pa_types.h \
				$(COMMON_SRCDIR)/stl_pkt.h \
				$(COMMON_SRCDIR)/stl_pm.h \
				$(COMMON_SRCDIR)/stl_sm_priv.h \
				$(COMMON_SRCDIR)/stl_sm_types.h \
				$(COMMON_SRCDIR)/stl_sa_priv.h \
				$(COMMON_SRCDIR)/stl_sa_types.h \
				$(COMMON_SRCDIR)/stl_sd.h \
				$(COMMON_SRCDIR)/stl_t.h \
				$(COMMON_SRCDIR)/stl_types.h \
				$(COMMON_SRCDIR)/stl_em_eostl.h \
				$(COMMON_SRCDIR)/stl_ea_eostl.h \
				$(COMMON_SRCDIR)/stl_eepha_eostl.h \
				$(COMMON_SRCDIR)/stl_rmpp.h \
				ib_debug_osd.h \
				# Add more h hpp files here
				# bldver_osd.h \
				# $(COMMON_SRCDIR)/bldver.h \
				# $(COMMON_SRCDIR)/cm_params.h \
				# $(COMMON_SRCDIR)/gsi_params.h \
				# $(COMMON_SRCDIR)/ib_gsi.h \
				# $(COMMON_SRCDIR)/ibt.h \
				# $(COMMON_SRCDIR)/ib_smi.h \
				# $(COMMON_SRCDIR)/sd_params.h \
				# $(COMMON_SRCDIR)/vpi_export.h \

ifeq "$(IB_STACK)" "OPENIB"
INCLUDE_TARGETS	+= \
				$(MOD_DIR)/../UserCommon/Inc/ibt.h \
				$(COMMON_SRCDIR)/ib_avtracker.h \
				$(COMMON_SRCDIR)/ib_ibt.h \
				$(COMMON_SRCDIR)/umadt.h \
				$(COMMON_SRCDIR)/vpi.h \
				$(COMMON_SRCDIR)/vpi_export.h \
				# Add more h hpp files here
endif

ifeq "$(IB_STACK)" "IBACCESS"
INCLUDE_TARGETS	+= \
				$(COMMON_SRCDIR)/ib_avtracker.h \
				$(COMMON_SRCDIR)/ib_cm.h \
				$(COMMON_SRCDIR)/ib_ibt.h \
				$(COMMON_SRCDIR)/umadt.h \
				$(COMMON_SRCDIR)/vpi.h \
				$(COMMON_SRCDIR)/vpi_export.h \
				# Add more h hpp files here
endif
# Non-compiled files
MISC_FILES		= 
# all source files
SOURCES			= $(CFILES) $(CCFILES) $(LFILES) $(RSCFILES) $(IDLFILE)
# Source files to include in DSP File
DSP_SOURCES		= $(INCLUDE_TARGETS) $(SOURCES) $(MISC_FILES) \
				  $(RSCFILES) $(DEFFILE) $(MAKEFILE) 
# all object files
OBJECTS			= $(CFILES:.c=$(OBJ_SUFFIX)) $(CCFILES:.cpp=$(OBJ_SUFFIX)) \
				  $(LFILES:.lex=$(OBJ_SUFFIX))
RSCOBJECTS		= $(RSCFILES:.rc=$(RES_SUFFIX))
# targets to build during LIBS phase
LIB_TARGETS_IMPLIB	=
LIB_TARGETS_ARLIB	= 
LIB_TARGETS_EXP		= $(LIB_TARGETS_IMPLIB:$(ARLIB_SUFFIX)=$(EXP_SUFFIX))
LIB_TARGETS_MISC	= 
# targets to build during CMDS phase
CMD_TARGETS_SHLIB	= 
CMD_TARGETS_EXE		= $(EXECUTABLE)
CMD_TARGETS_MISC	=
CMD_TARGETS_DRIVER	= 
# files to remove during clean phase
CLEAN_TARGETS_MISC	=  
CLEAN_TARGETS		= $(OBJECTS) $(RSCOBJECTS) $(IDL_TARGETS) $(CLEAN_TARGETS_MISC)
# other files to remove during clobber phase
CLOBBER_TARGETS_MISC=
# sub-directory to install to within bin
BIN_SUBDIR		= 
# sub-directory to install to within include
INCLUDE_SUBDIR		=

# Additional Settings
#CLOCALDEBUG	= User defined C debugging compilation flags [Empty]
#CCLOCALDEBUG	= User defined C++ debugging compilation flags [Empty]
#CLOCAL	= User defined C flags for compiling [Empty]
#CCLOCAL	= User defined C++ flags for compiling [Empty]
#BSCLOCAL	= User flags for Browse File Builder [Empty]
#DEPENDLOCAL	= user defined makedepend flags [Empty]
#LINTLOCAL	= User defined lint flags [Empty]
#LOCAL_INCLUDE_DIRS	= User include directories to search for C/C++ headers [Empty]
#LDLOCAL	= User defined C flags for linking [Empty]
#IMPLIBLOCAL	= User flags for Object Library Manager [Empty]
#MIDLLOCAL	= User flags for IDL compiler [Empty]
#RSCLOCAL	= User flags for resource compiler [Empty]
#LOCALDEPLIBS	= User libraries to include in dependencies [Empty]
#LOCALLIBS		= User libraries to use when linking [Empty]
#				(in addition to LOCALDEPLIBS)
#LOCAL_LIB_DIRS	= User library directories for libpaths [Empty]

LOCALDEPLIBS = 

# Include Make Rules definitions and rules
include $(TL_DIR)/IbAccess/UserLinux/Makerules.module

COMMON_SRCDIR = $(MOD_DIR)/../Common/Inc

#=============================================================================#
# Overrides:
#-----------------------------------------------------------------------------#
#CCOPT			=	# C++ optimization flags, default lets build config decide
#COPT			=	# C optimization flags, default lets build config decide
#SUBSYSTEM = Subsystem to build for (none, console or windows) [none]
#					 (Windows Only)
#USEMFC	= How Windows MFC should be used (none, static, shared, no_mfc) [none]
#				(Windows Only)
#=============================================================================#

#=============================================================================#
# Rules:
#-----------------------------------------------------------------------------#
# process Sub-directories
include $(TL_DIR)/Makerules/Maketargets.toplevel

# build cmds and libs
include $(TL_DIR)/Makerules/Maketargets.build

# install for includes, libs and cmds phases
include $(TL_DIR)/Makerules/Maketargets.install

# install for stage phase
ifeq "$(IB_STACK)" "OPENIB"
STAGE::
ifeq "$(PRODUCT)" "OPENIB_FF"
	$(VS)$(STAGE_INSTALL) $(STAGE_INSTALL_DIR_OPT) $(PROJ_STAGE_OPAMGT_DIR) $(INCLUDE_TARGETS)
endif
else
include $(TL_DIR)/Makerules/Maketargets.stage
endif

# Unit test execution
#include $(TL_DIR)/Makerules/Maketargets.runtest

#=============================================================================#

#=============================================================================#
# DO NOT DELETE THIS LINE -- make depend depends on it.
#=============================================================================#
