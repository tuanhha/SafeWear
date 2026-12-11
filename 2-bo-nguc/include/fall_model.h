// ========================================================================
// TỔNG QUAN: mô hình phát hiện ngã Random Forest (SINH TỰ ĐỘNG)
// File do script huấn luyện xuất ra, không viết tay. Mỗi hàm sw_fall_treeN là một cây quyết định
// dạng if/else trên 9 đặc trưng f[0..8] (thứ tự trong mlEvaluate() của main.cpp),
// trả 1 nếu cây cho là ngã. sw_fall_model_votes cộng phiếu của 15 cây (0..15).
// ========================================================================
#pragma once
#include <stdint.h>

// ★★★ KHU N4c: 15 CÂY QUYẾT ĐỊNH (SINH TỰ ĐỘNG TỪ DỮ LIỆU) ★★★
// Xuất bởi tools/export_fall_model_c.py sau khi huấn luyện trên laptop. Được gọi từ KHU N4.
#define SW_FALL_MODEL_TREES 15

static inline uint8_t sw_fall_tree0(const float *f) {
  if (f[0] <= 0.7273873686790466) {
    if (f[5] <= 1909.5) {
      return 0;
    } else {
      if (f[7] <= 265.5) {
        return 0;
      } else {
        if (f[7] <= 329.0) {
          if (f[2] <= 41.385536193847656) {
            return 1;
          } else {
            return 0;
          }
        } else {
          if (f[8] <= 50.5) {
            if (f[5] <= 8221.0) {
              return 1;
            } else {
              return 1;
            }
          } else {
            if (f[1] <= 0.35359127819538116) {
              return 1;
            } else {
              return 1;
            }
          }
        }
      }
    }
  } else {
    if (f[7] <= 1605.5) {
      return 0;
    } else {
      if (f[2] <= 13.165597438812256) {
        return 0;
      } else {
        return 0;
      }
    }
  }
}
static inline uint8_t sw_fall_tree1(const float *f) {
  if (f[3] <= 296.5) {
    if (f[7] <= 298.5) {
      return 0;
    } else {
      if (f[0] <= 0.7809118032455444) {
        if (f[1] <= 0.48675405979156494) {
          return 1;
        } else {
          return 0;
        }
      } else {
        return 0;
      }
    }
  } else {
    if (f[5] <= 4707.0) {
      if (f[0] <= 0.6972188949584961) {
        if (f[8] <= 105.0) {
          return 1;
        } else {
          if (f[7] <= 309.5) {
            return 0;
          } else {
            if (f[1] <= 0.5001838207244873) {
              return 1;
            } else {
              return 1;
            }
          }
        }
      } else {
        return 0;
      }
    } else {
      if (f[6] <= 1645.0) {
        if (f[1] <= 0.500182256102562) {
          if (f[2] <= 9.16657018661499) {
            if (f[4] <= 133.5) {
              return 0;
            } else {
              return 1;
            }
          } else {
            if (f[6] <= 1085.5) {
              return 1;
            } else {
              return 1;
            }
          }
        } else {
          return 0;
        }
      } else {
        return 0;
      }
    }
  }
}
static inline uint8_t sw_fall_tree2(const float *f) {
  if (f[7] <= 301.0) {
    return 0;
  } else {
    if (f[3] <= 1102.5) {
      if (f[0] <= 0.8010629117488861) {
        if (f[6] <= 994.5) {
          return 0;
        } else {
          if (f[6] <= 1107.0) {
            if (f[1] <= 0.4559478759765625) {
              return 1;
            } else {
              return 0;
            }
          } else {
            if (f[1] <= 0.5194211304187775) {
              return 1;
            } else {
              return 0;
            }
          }
        }
      } else {
        return 0;
      }
    } else {
      if (f[6] <= 1732.0) {
        return 0;
      } else {
        return 0;
      }
    }
  }
}
static inline uint8_t sw_fall_tree3(const float *f) {
  if (f[5] <= 1969.5) {
    return 0;
  } else {
    if (f[6] <= 1693.0) {
      if (f[7] <= 1003.5) {
        if (f[2] <= 18.224448204040527) {
          if (f[1] <= 0.09235505759716034) {
            if (f[0] <= 0.7429418563842773) {
              return 1;
            } else {
              return 0;
            }
          } else {
            if (f[0] <= 0.746599018573761) {
              return 1;
            } else {
              return 0;
            }
          }
        } else {
          if (f[8] <= 97.0) {
            return 0;
          } else {
            if (f[1] <= 0.5278598666191101) {
              return 1;
            } else {
              return 0;
            }
          }
        }
      } else {
        if (f[5] <= 3216.5) {
          return 0;
        } else {
          if (f[6] <= 1524.0) {
            if (f[7] <= 2709.0) {
              return 1;
            } else {
              return 1;
            }
          } else {
            if (f[0] <= 0.7676346600055695) {
              return 1;
            } else {
              return 0;
            }
          }
        }
      }
    } else {
      if (f[2] <= 12.68423318862915) {
        return 0;
      } else {
        return 0;
      }
    }
  }
}
static inline uint8_t sw_fall_tree4(const float *f) {
  if (f[0] <= 0.7275421619415283) {
    if (f[4] <= 491.5) {
      if (f[1] <= 0.5549761950969696) {
        if (f[3] <= 253.5) {
          return 0;
        } else {
          if (f[6] <= 1011.5) {
            return 1;
          } else {
            if (f[6] <= 1104.5) {
              return 1;
            } else {
              return 1;
            }
          }
        }
      } else {
        return 0;
      }
    } else {
      return 0;
    }
  } else {
    if (f[0] <= 0.8020889163017273) {
      if (f[3] <= 308.0) {
        return 0;
      } else {
        return 0;
      }
    } else {
      return 0;
    }
  }
}
static inline uint8_t sw_fall_tree5(const float *f) {
  if (f[7] <= 301.0) {
    return 0;
  } else {
    if (f[2] <= 14.881493091583252) {
      if (f[1] <= 0.13131780922412872) {
        if (f[3] <= 543.0) {
          if (f[0] <= 0.8052814304828644) {
            return 1;
          } else {
            return 0;
          }
        } else {
          if (f[6] <= 1307.5) {
            if (f[7] <= 1057.0) {
              return 0;
            } else {
              return 1;
            }
          } else {
            if (f[0] <= 0.7825232148170471) {
              return 1;
            } else {
              return 0;
            }
          }
        }
      } else {
        if (f[2] <= 12.760739803314209) {
          if (f[0] <= 0.8865610957145691) {
            return 1;
          } else {
            return 0;
          }
        } else {
          if (f[3] <= 393.5) {
            return 0;
          } else {
            if (f[0] <= 0.8303587138652802) {
              return 1;
            } else {
              return 0;
            }
          }
        }
      }
    } else {
      if (f[0] <= 0.7266317307949066) {
        if (f[6] <= 1000.0) {
          return 0;
        } else {
          if (f[2] <= 45.68704795837402) {
            if (f[0] <= 0.6927473843097687) {
              return 1;
            } else {
              return 1;
            }
          } else {
            if (f[2] <= 45.8464241027832) {
              return 1;
            } else {
              return 1;
            }
          }
        }
      } else {
        return 0;
      }
    }
  }
}
static inline uint8_t sw_fall_tree6(const float *f) {
  if (f[0] <= 0.7129055857658386) {
    if (f[5] <= 1909.5) {
      return 0;
    } else {
      if (f[6] <= 1004.0) {
        return 0;
      } else {
        if (f[5] <= 2033.5) {
          if (f[7] <= 273.0) {
            return 0;
          } else {
            return 1;
          }
        } else {
          if (f[6] <= 1084.5) {
            if (f[2] <= 29.516836166381836) {
              return 1;
            } else {
              return 1;
            }
          } else {
            if (f[5] <= 2068.0) {
              return 1;
            } else {
              return 1;
            }
          }
        }
      }
    }
  } else {
    if (f[3] <= 649.5) {
      if (f[7] <= 1465.0) {
        return 0;
      } else {
        if (f[8] <= 624.5) {
          return 0;
        } else {
          return 0;
        }
      }
    } else {
      if (f[3] <= 663.0) {
        return 1;
      } else {
        return 0;
      }
    }
  }
}
static inline uint8_t sw_fall_tree7(const float *f) {
  if (f[7] <= 301.0) {
    return 0;
  } else {
    if (f[0] <= 0.7365619242191315) {
      if (f[6] <= 996.5) {
        return 0;
      } else {
        if (f[6] <= 1135.5) {
          if (f[0] <= 0.6886761486530304) {
            if (f[5] <= 5383.0) {
              return 1;
            } else {
              return 1;
            }
          } else {
            return 1;
          }
        } else {
          return 1;
        }
      }
    } else {
      if (f[3] <= 396.5) {
        if (f[0] <= 0.8706441521644592) {
          return 0;
        } else {
          return 0;
        }
      } else {
        return 0;
      }
    }
  }
}
static inline uint8_t sw_fall_tree8(const float *f) {
  if (f[0] <= 0.7273873686790466) {
    if (f[6] <= 1034.5) {
      if (f[1] <= 0.40331149101257324) {
        if (f[0] <= 0.4573648124933243) {
          return 1;
        } else {
          return 1;
        }
      } else {
        return 0;
      }
    } else {
      if (f[5] <= 1907.0) {
        return 0;
      } else {
        if (f[1] <= 0.5529872477054596) {
          if (f[6] <= 1072.0) {
            if (f[3] <= 444.5) {
              return 1;
            } else {
              return 1;
            }
          } else {
            if (f[1] <= 0.4610423892736435) {
              return 1;
            } else {
              return 1;
            }
          }
        } else {
          return 0;
        }
      }
    }
  } else {
    if (f[3] <= 393.5) {
      return 0;
    } else {
      if (f[3] <= 402.5) {
        return 0;
      } else {
        return 0;
      }
    }
  }
}
static inline uint8_t sw_fall_tree9(const float *f) {
  if (f[0] <= 0.7273873686790466) {
    if (f[7] <= 287.0) {
      return 0;
    } else {
      if (f[2] <= 65.53496932983398) {
        if (f[6] <= 1000.0) {
          return 0;
        } else {
          if (f[5] <= 2308.0) {
            if (f[5] <= 2204.0) {
              return 1;
            } else {
              return 1;
            }
          } else {
            if (f[6] <= 1104.5) {
              return 1;
            } else {
              return 1;
            }
          }
        }
      } else {
        return 0;
      }
    }
  } else {
    if (f[5] <= 5356.5) {
      return 0;
    } else {
      if (f[6] <= 1266.0) {
        return 0;
      } else {
        return 0;
      }
    }
  }
}
static inline uint8_t sw_fall_tree10(const float *f) {
  if (f[5] <= 1969.5) {
    return 0;
  } else {
    if (f[6] <= 1714.5) {
      if (f[0] <= 0.7349783480167389) {
        if (f[6] <= 1009.5) {
          return 0;
        } else {
          if (f[7] <= 309.5) {
            return 1;
          } else {
            if (f[2] <= 29.087563514709473) {
              return 1;
            } else {
              return 1;
            }
          }
        }
      } else {
        if (f[0] <= 0.8024616539478302) {
          if (f[6] <= 1092.0) {
            return 0;
          } else {
            return 1;
          }
        } else {
          return 0;
        }
      }
    } else {
      return 0;
    }
  }
}
static inline uint8_t sw_fall_tree11(const float *f) {
  if (f[0] <= 0.7365619242191315) {
    if (f[5] <= 1909.5) {
      return 0;
    } else {
      if (f[6] <= 995.0) {
        return 0;
      } else {
        if (f[0] <= 0.7057651877403259) {
          if (f[6] <= 1104.5) {
            if (f[1] <= 0.4559478759765625) {
              return 1;
            } else {
              return 1;
            }
          } else {
            if (f[7] <= 345.5) {
              return 1;
            } else {
              return 1;
            }
          }
        } else {
          if (f[2] <= 15.205016613006592) {
            return 1;
          } else {
            return 0;
          }
        }
      }
    }
  } else {
    return 0;
  }
}
static inline uint8_t sw_fall_tree12(const float *f) {
  if (f[7] <= 301.0) {
    return 0;
  } else {
    if (f[2] <= 18.158525466918945) {
      if (f[7] <= 1142.0) {
        if (f[0] <= 0.7470978796482086) {
          return 1;
        } else {
          return 0;
        }
      } else {
        if (f[0] <= 0.8444471955299377) {
          return 1;
        } else {
          return 0;
        }
      }
    } else {
      if (f[6] <= 995.0) {
        return 0;
      } else {
        if (f[8] <= 440.0) {
          if (f[2] <= 31.026339530944824) {
            if (f[0] <= 0.7130671143531799) {
              return 1;
            } else {
              return 0;
            }
          } else {
            if (f[1] <= 0.5194211304187775) {
              return 1;
            } else {
              return 0;
            }
          }
        } else {
          if (f[0] <= 0.6847126185894012) {
            return 1;
          } else {
            return 0;
          }
        }
      }
    }
  }
}
static inline uint8_t sw_fall_tree13(const float *f) {
  if (f[5] <= 1961.5) {
    return 0;
  } else {
    if (f[2] <= 16.600279808044434) {
      if (f[6] <= 1347.0) {
        if (f[7] <= 1142.0) {
          if (f[1] <= 0.0969986841082573) {
            if (f[2] <= 5.58922004699707) {
              return 0;
            } else {
              return 1;
            }
          } else {
            if (f[0] <= 0.7374149262905121) {
              return 1;
            } else {
              return 0;
            }
          }
        } else {
          if (f[0] <= 0.8444471955299377) {
            return 1;
          } else {
            return 0;
          }
        }
      } else {
        if (f[5] <= 8324.0) {
          if (f[5] <= 7422.5) {
            return 0;
          } else {
            if (f[3] <= 1054.5) {
              return 1;
            } else {
              return 0;
            }
          }
        } else {
          if (f[6] <= 1718.0) {
            if (f[5] <= 8449.0) {
              return 1;
            } else {
              return 1;
            }
          } else {
            return 0;
          }
        }
      }
    } else {
      if (f[6] <= 1004.0) {
        return 0;
      } else {
        if (f[2] <= 24.273669242858887) {
          if (f[5] <= 3205.5) {
            if (f[8] <= 406.0) {
              return 1;
            } else {
              return 0;
            }
          } else {
            if (f[5] <= 4380.0) {
              return 1;
            } else {
              return 1;
            }
          }
        } else {
          if (f[0] <= 0.6965870559215546) {
            if (f[7] <= 265.5) {
              return 0;
            } else {
              return 1;
            }
          } else {
            return 0;
          }
        }
      }
    }
  }
}
static inline uint8_t sw_fall_tree14(const float *f) {
  if (f[7] <= 301.0) {
    return 0;
  } else {
    if (f[6] <= 1693.0) {
      if (f[7] <= 983.5) {
        if (f[2] <= 19.17096519470215) {
          if (f[1] <= 0.0870053879916668) {
            if (f[2] <= 5.432126760482788) {
              return 0;
            } else {
              return 1;
            }
          } else {
            if (f[7] <= 790.5) {
              return 0;
            } else {
              return 0;
            }
          }
        } else {
          if (f[1] <= 0.520178347826004) {
            if (f[0] <= 0.7714646756649017) {
              return 1;
            } else {
              return 0;
            }
          } else {
            return 0;
          }
        }
      } else {
        if (f[0] <= 0.7363861501216888) {
          if (f[4] <= 223.0) {
            return 1;
          } else {
            if (f[4] <= 237.0) {
              return 1;
            } else {
              return 1;
            }
          }
        } else {
          if (f[0] <= 0.8010629117488861) {
            return 0;
          } else {
            return 0;
          }
        }
      }
    } else {
      if (f[2] <= 12.795664310455322) {
        return 0;
      } else {
        return 0;
      }
    }
  }
}
static inline uint8_t sw_fall_model_votes(const float *f) {
  return sw_fall_tree0(f) + sw_fall_tree1(f) + sw_fall_tree2(f) + sw_fall_tree3(f) + sw_fall_tree4(f) + sw_fall_tree5(f) + sw_fall_tree6(f) + sw_fall_tree7(f) + sw_fall_tree8(f) + sw_fall_tree9(f) + sw_fall_tree10(f) + sw_fall_tree11(f) + sw_fall_tree12(f) + sw_fall_tree13(f) + sw_fall_tree14(f);
}
